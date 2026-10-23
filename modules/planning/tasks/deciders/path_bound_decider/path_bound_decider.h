/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_DECIDERS_PATH_BOUND_DECIDER_PATH_BOUND_DECIDER_H_
#define PLANNING_TASKS_DECIDERS_PATH_BOUND_DECIDER_PATH_BOUND_DECIDER_H_

#include <array>
#include <cstdint>
#include <limits>
#include <string>

#include "common/path/path_boundary.h"
#include "tasks/task.h"
#include "common/filter/mean_filter.h"

namespace deepway {
namespace planning {

class PathBoundDecider : public Task {
 public:
  // PathBoundPoint contains: (s, l_min, l_max).
  using PathBoundPoint = std::tuple<double, double, double>;
  // PathBound contains a vector of PathBoundPoint.
  using PathBound = std::vector<PathBoundPoint>;
  // ObstacleEdge contains: (is_start_s, s, l_min, l_max, obstacle_id).
  using ObstacleEdge = std::tuple<int, double, double, double, std::string>;

 public:
  struct ObstacleBoundSection {
    size_t start_idx;
    size_t end_idx;
    std::string obstacle_id;
    double start_l;
    double end_l;
    std::vector<ObstacleBoundSection> obs_bounds;

    ObstacleBoundSection() = default;

    ObstacleBoundSection(
        const size_t input_start_idx, const size_t input_end_idx,
        const std::string& input_id, 
        const double input_start_l,
        const double input_end_l) {
      start_idx = input_start_idx;
      end_idx = input_end_idx;
      obstacle_id = input_id;
      start_l = input_start_l;
      end_l = input_end_l;
      obs_bounds.clear();
    }

    ObstacleBoundSection(
        const size_t input_start_idx, const size_t input_end_idx,
        const std::string& input_id,
        const double input_start_l,
        const double input_end_l,
        const std::vector<ObstacleBoundSection>& input_obs_bounds) {
      start_idx = input_start_idx;
      end_idx = input_end_idx;
      obstacle_id = input_id;
      start_l = input_start_l;
      end_l = input_end_l;
      obs_bounds = input_obs_bounds;
    }

    ObstacleBoundSection(const ObstacleBoundSection& other) {
      start_idx = other.start_idx;
      end_idx = other.end_idx;
      obstacle_id = other.obstacle_id;
      obs_bounds = other.obs_bounds;
      start_l = other.start_l;
      end_l = other.end_l;
    }

    ObstacleBoundSection(
        const ObstacleBoundSection& other,
        const std::vector<ObstacleBoundSection>& input_obs_bounds) {
      start_idx = other.start_idx;
      end_idx = other.end_idx;
      obstacle_id = other.obstacle_id;
      start_l = other.start_l;
      end_l = other.end_l;
      obs_bounds = input_obs_bounds;
    }
  };

  enum BlockType {
    kNo = 0,
    kLaneBound,
    kLeftObstacleRightLane,
    kRightObstacleLeftLane,
    kBothSideObstacleLane,
    kObstacleLateral,
    kLeftObstacleLong,
    kRightObstacleLong,
  };

 public:
  PathBoundDecider(const pnc::TaskConfig& config,
                   const std::shared_ptr<PlanningInternal>& internal);
  void Init(const pnc::TaskConfig& config) override;
  void Reset() override;
  bool Process(std::shared_ptr<ReferenceLineInfo> const reference_line_info, 
               Frame* const frame) override;

 private:
  enum class BlockingDebugPhase {
    kNone = 0,
    kRegularInitKappa,
    kRegularCheck,
  };

  enum class OccPathPlanningSpeedBand {
    kUnder10Kmh = 0,
    kUnder20Kmh,
    kOver20Kmh,
  };

  enum class NonTollOccPolicyResetReason {
    kNone = 0,
    kFlagDisabled,
    kTollGate,
    kHighSpeed,
    kReferenceLineChanged,
    kReferenceSJump,
    kInvalidReferenceLine,
    kLargeKappa,
  };

  struct PathBoundBlockingResult {
    bool valid = false;
    BlockType type = BlockType::kNo;
    double detected_s = 0.0;
    double trim_s = 0.0;
    bool obstacle_is_occ = false;
    std::string obstacle_id;
  };

  struct TollGateAvmBoundarySample {
    double s = 0.0;
    bool left_valid = false;
    bool right_valid = false;
    bool left_observed = false;
    bool right_observed = false;
    bool left_constrained = false;
    bool right_constrained = false;
    bool left_center_eligible = false;
    bool right_center_eligible = false;
    double left_l = 0.0;
    double right_l = 0.0;
  };

  struct TollGatePassThroughTarget {
    double s = 0.0;
    double l = 0.0;
  };

  struct TollGateAvmCenterSelection {
    TollGatePassThroughTarget target;
    size_t candidate_count = 0U;
    size_t suppressed_count = 0U;
  };

  struct TollGateAvmCenterObservation {
    TollGateAvmRoadBoundaryObservation boundary;
    bool left_curb_valid = false;
    bool right_curb_valid = false;
  };
  using TollGateAvmCenterObservations =
      std::array<TollGateAvmCenterObservation, 4>;

  void InitPathBoundDecider(const Frame& frame,
                            const ReferenceLineInfo& reference_line_info);
  void TrimPathBounds(const int path_blocked_idx,
                      std::vector<std::tuple<double, double, double>>* const
                          path_boundaries) const;
  
  bool InitPathBound(
      std::vector<std::tuple<double, double, double>>* const path_bound);

  bool InitLaneBoundByFallbackBound(
      const std::vector<std::tuple<double, double, double>>& fallback_bound,
      std::vector<std::tuple<double, double, double>>* const lane_bound);

  bool InitObstacleBoundByLaneBound(
      const ReferenceLineInfo& reference_line_info,
      const std::vector<std::tuple<double, double, double>>& lane_bound,
      std::vector<std::tuple<double, double, double>>* const obstacles_bound);

  bool GenerateRegularFallBackBound(
      const ReferenceLineInfo& reference_line_info,
      const std::pair<double, double>& shift_distance,
      const std::pair<double, double>& adc_bound,
      std::vector<std::tuple<double, double, double>>* const fallback_bound);
  bool GeneratePullOverFallBackBound(
      const ReferenceLineInfo& reference_line_info,
      const std::pair<double, double>& adc_bound,
      std::vector<std::tuple<double, double, double>>* const fallback_bound);

  bool GenerateEmergencyPullOverBound(
      const ReferenceLineInfo& reference_line_info,
      std::vector<std::tuple<double, double, double>>* const lane_bound,
      std::vector<std::tuple<double, double, double>>* const obstacles_bound,
      std::string* const blocking_obstacle_id, bool* const is_bound_clear);

  bool GenerateRegularBound(
      const ReferenceLineInfo& reference_line_info,
      std::vector<std::tuple<double, double, double>>* const lane_bound,
      std::vector<std::tuple<double, double, double>>* const obstacles_bound,
      std::string* const blocking_obstacle_id, bool* const is_bound_clear);

  void ApplyLeadIntervalRoadWidthConstraint(
      const ReferenceLineInfo& reference_line_info,
      PathBound* const lane_bound, PathBound* const obstacles_bound) const;

  bool GenerateStaticObstaclesBound(
      const ReferenceLineInfo& reference_line_info,
      std::vector<std::tuple<double, double, double>>* const obstacles_bound,
      std::vector<ObstacleBoundSection>* const left_obstacle_bound_sections,
      std::vector<ObstacleBoundSection>* const right_obstacle_bound_sections);

  void ApplyTollGateOccBoundaryStabilization(
      const ReferenceLineInfo& reference_line_info,
      const PathBound& lane_bound,
      const std::vector<ObstacleBoundSection>& left_obstacle_bound_sections,
      const std::vector<ObstacleBoundSection>& right_obstacle_bound_sections,
      PathBound* const obstacles_bound);

  void ApplyTollGateOccOppositeSideExpansion(
      const ReferenceLineInfo& reference_line_info,
      const std::vector<ObstacleBoundSection>& left_obstacle_bound_sections,
      const std::vector<ObstacleBoundSection>& right_obstacle_bound_sections,
      PathBound* const lane_bound, PathBound* const obstacles_bound) const;

  bool FindTollGateOccPassThroughPoint(
      const PathBoundary& regular_boundary,
      TollGatePassThroughTarget* const target) const;

  void PrepareTollGateAvmRoadBoundaryConstraint(
      const ReferenceLineInfo& reference_line_info,
      const PathBound& lane_bound);

  void ApplyPreparedTollGateAvmRoadBoundaryConstraint(
      PathBound* const lane_bound, PathBound* const obstacles_bound);

  double CalculateTollGateAvmFarBoundarySafetyBuffer(
      const TollGateAvmBoundarySample& sample,
      const double unbuffered_corridor_width) const;

  bool IsTollGateAvmFarBoundarySafetyBufferApplicable(
      const TollGateAvmBoundarySample& sample) const;

  double CalculateTollGateAvmFarRightExtraBuffer(
      const TollGateAvmBoundarySample& sample,
      const double symmetric_corridor_width) const;

  bool HasTollGateAvmNarrowCorridorForWeights(
      const TollGateAvmCenterObservations& observations) const;

  bool FindTollGateAvmPassThroughPoint(
      const ReferenceLineInfo& reference_line_info,
      const TollGatePassThroughTarget* occ_target,
      TollGateAvmCenterSelection* const selection) const;

  void PrepareTollGateAvmCenterObservations(
      const ReferenceLine& avm_reference_line,
      TollGateAvmCenterObservations& observations);

  double CalculateTollGateAvmSingleSideCenterWeight(
      const TollGateAvmBoundarySample& sample, double center_l,
      double occ_center_l) const;

  void UpdateTollGateAvmCenterSuppressionFilter(
      const TollGateAvmCenterSelection& selection) const;

  void SetTollGateAvmOccPassThroughPoint(
      const ReferenceLineInfo& reference_line_info,
      PathBoundary* const regular_boundary) const;

  void ResetTollGateAvmCenterRamp() const;

  double UpdateTollGateAvmCenterRampGain(double ego_s) const;

  void ResetTollGateAvmCenterLEma() const;

  double FilterTollGateAvmCenterL(double raw_center_l) const;

  void ResetTollGateOccBoundaryStabilization();

  void ResetTollGateOccTargetLEma() const;

  double FilterTollGateOccPassThroughTargetL(double raw_target_l) const;

  void ResetRegularPathBoundBlockingDebug() const;

  void RecordRegularPathBoundBlockingDebug(
      const BlockingDebugPhase phase,
      const PathBoundBlockingResult& result) const;

  bool UpdateLaneBoundByObstacleBound(
      const std::vector<std::tuple<double, double, double>>& obstacles_bound,
      std::vector<std::tuple<double, double, double>>* const lane_bound);

  bool GetBoundaryFromLanesAndADC(
      const ReferenceLineInfo& reference_line_info,
      const std::pair<double, double>& shift_distance,
      const std::pair<double, double>& adc_bound,
      std::vector<std::tuple<double, double, double>>* const path_bound);
  void UpdatePullOverBoundaryByLaneAndADC(
      const ReferenceLineInfo& reference_line_info,
      const std::pair<double, double>& adc_bound,
      std::vector<std::tuple<double, double, double>>* const path_bound);
  bool GetBoundaryFromRoad(
      const ReferenceLineInfo& reference_line_info,
      std::vector<std::tuple<double, double, double>>* const path_bound);

  void UpdateObstaclesBoundaryAndCenterLine(
      size_t idx, double left_bound, double right_bound,
      std::vector<std::tuple<double, double, double>>* const path_boundaries,
      double* const center_line);

  bool GeneratePathBoundary(
      const std::vector<std::pair<double, double>>& lane_bound_pair,
      const std::vector<std::pair<double, double>>& obstacles_bound_pair,
      std::vector<std::pair<double, double>>* const path_bound_pair);

  bool UpdatePathBoundWithKappa(
      const size_t idx, const double left_bound, const double right_bound,
      const double width_limited_by_kappa,
      std::vector<std::tuple<double, double, double>>* const lane_bound) const;

  double GetBufferBetweenADCCenterAndEdge();

  std::vector<std::tuple<int, double, double, double, std::string>>
  SortObstaclesForSweepLine(
      const IndexedList<std::string, Obstacle>& indexed_obstacles);

  double GetWidthAccordingtoKappa(
      const double kappa, const double margin) const;

  void SampleKappas(
      const ReferenceLine& reference_line,
      const double s_range_start, 
      const double s_range_end,
      const double s_resolution,
      std::vector<double>* const sample_kappas) const;

  void FiltKappas(
      const std::vector<double>& origin_kappas,
      std::vector<double>* const filted_kappas) const;

  double GetWidthAccordingKappa(
      const double length, const double width,
      const double kappa, const double margin) const;

  bool ExtendBound(
      const std::vector<ObstacleBoundSection>& left_obstacle_bound_sections,
      const std::vector<ObstacleBoundSection>& right_obstacle_bound_sections,
      std::vector<ObstacleBoundSection>* const externded_left_obstacle_bound_sections,
      std::vector<ObstacleBoundSection>* const externded_right_obstacle_bound_sections,
      std::vector<std::tuple<double, double, double>>* const lane_bound,
      std::vector<std::tuple<double, double, double>>* const obstacles_bound)
      const;

  void ExtendLaneBound(
      const std::vector<ObstacleBoundSection>& sections, const bool is_left,
      const std::vector<std::tuple<double, double, double>>& obstacles_bound,
      std::vector<std::tuple<double, double, double>>* const lane_bound) const;

  bool CheckBlocking(
      const ReferenceLineInfo& reference_line_info,
      const std::vector<ObstacleBoundSection>& externded_left_obstacle_bound_sections,
      const std::vector<ObstacleBoundSection>& externded_right_obstacle_bound_sections,
      const std::vector<std::tuple<double, double, double>>& origin_obstacles_bound,
      std::vector<std::tuple<double, double, double>>* const lane_bound,
      std::vector<std::tuple<double, double, double>>* const obstacles_bound,
      std::string* const blocking_obstacle_id,
      bool* const is_bound_clear) const;

  void LeftObstacleRightLaneBlockInfo(
      const int path_blocked_idx,
      const std::vector<ObstacleBoundSection>& externded_left_obstacle_bound_sections,
      const std::vector<std::tuple<double, double, double>>& origin_obstacles_bound,
      const std::vector<std::tuple<double, double, double>>& lane_bound,
      int* const left_blocked_idx,
      std::string* const blocking_obstacle_id) const;

  void RightObstacleLeftLaneBlockInfo(
      const int path_blocked_idx,
      const std::vector<ObstacleBoundSection>& externded_right_obstacle_bound_sections,
      const std::vector<std::tuple<double, double, double>>& origin_obstacles_bound,
      const std::vector<std::tuple<double, double, double>>& lane_bound,
      int* const right_blocked_idx,
      std::string* const right_blocking_obstacle_id) const;


  void BothSideObstacleLaneBlockInfo(
      const int path_blocked_idx,
      const std::vector<ObstacleBoundSection>& externded_left_obstacle_bound_sections,
      const std::vector<ObstacleBoundSection>& externded_right_obstacle_bound_sections,
      const std::vector<std::tuple<double, double, double>>& origin_obstacles_bound,
      const std::vector<std::tuple<double, double, double>>& lane_bound,
      int* const left_blocked_idx,
      std::string* const left_blocking_obstacle_id,
      int* const right_blocked_idx,
      std::string* const right_blocking_obstacle_id) const;

  void ObstacleLateralBlockInfo(
      const int path_blocked_idx,
      const std::vector<ObstacleBoundSection>& externded_left_obstacle_bound_sections,
      const std::vector<ObstacleBoundSection>& externded_right_obstacle_bound_sections,
      const std::vector<std::tuple<double, double, double>>& origin_obstacles_bound,
      int* const left_blocked_idx,
      std::string* const left_blocking_obstacle_id,
      int* const right_blocked_idx,
      std::string* const right_blocking_obstacle_id) const;

  void LeftObstacleLongBlockInfo(
      const int path_blocked_idx,
      const std::vector<ObstacleBoundSection>& externded_left_obstacle_bound_sections,
      int* const left_blocked_idx,
      std::string* const left_blocking_obstacle_id) const;

  void RightObstacleLongBlockInfo(
      const int path_blocked_idx,
      const std::vector<ObstacleBoundSection>& externded_right_obstacle_bound_sections,
      int* const right_blocked_idx,
      std::string* const right_blocking_obstacle_id) const;

  void FiltTrajectoryKappas(
      const ReferenceLine& reference_line, 
      const double s_range_start,
      const double s_range_end, 
      const double s_resolution,
      std::vector<double>* const filted_kappas);

  // Uses the last filtered kappa outside the sampled range and zero kappa
  // when filtering produced no samples, so a kappa coverage issue does not
  // interrupt the planning cycle.
  double GetFilteredKappa(const size_t index) const;

  int IsPointWithinPathBound(
      const ReferenceLineInfo& reference_line_info, const double x,
      const double y,
      const std::vector<std::tuple<double, double, double>>& path_bound) const;

  bool UpdatePullOverPosition(
      const ReferenceLineInfo& reference_line_info, 
      std::vector<std::tuple<double, double, double>>* const path_bound,
      std::vector<std::tuple<double, double, double>>* const lane_bound) const;

  void FindEmergencyPullOverS(
      const ReferenceLineInfo& reference_line_info,
      double* pull_over_s) const;

  bool SearchPullOverPosition(
      const ReferenceLineInfo& reference_line_info,
      const std::vector<std::tuple<double, double, double>>& path_bound,
      std::tuple<double, double, double, int>* const pull_over_configuration) const;

  void DrawDebugInfo(const PathBoundary& path_bound, const std::string& title);

  void DrawPullOverInfo(const ReferenceLine& reference_line);

  std::pair<double, double> UpdateShiftDistance(
      const ReferenceLine& reference_line);

  std::pair<double, double> ADCBoundWithBuffer(const Frame& frame,
      const ReferenceLineInfo& reference_line_info);

  bool GenerateEmergencyPullOverPolygon() const;

  bool ConvergentADCBound(
      const std::pair<double, double>& adc_bound,
      const PathBound& path_bound,
      std::vector<std::pair<double, double>>* const convergent_abc_bound);

  bool ExpandLaneBoundWithLaneBorrow(
      const PathBound& path_bound,
      std::vector<std::pair<double, double>>* expand_lane_width,
      double* const borrow_start_s, double* const borrow_end_s);

  bool ApplyBorrowSideDynamicObstacleLimitation(
      const ReferenceLineInfo& reference_line_info,
      const double borrow_start_s, const double borrow_end_s,
      const PathBound& origin_lane_bound, PathBound* const path_bound) const;

  void RecordLaneBorrowPathBoundDebug(
      const bool valid, const double borrow_start_s,
      const double borrow_end_s, const double expand_left_width,
      const double expand_right_width,
      const std::string& nudge_obstacle_id) const;

  void RecordBorrowSideDynamicLimitationDebug(
      const std::vector<std::string>& dynamic_obstacle_ids) const;

  std::string NudgeObstacleID();

  std::pair<double, double> NudgeObstacleAddtionalBuffer();

  bool IsInLeadVehicleFrontOverlapRange(const Obstacle& obstacle) const;

  double LookupLeadOverlapStaticObstacleBuffer(
      const Obstacle& obstacle, const double default_buffer) const;

  double NarrowCorridorStaticObstacleBuffer(
      const Obstacle& obstacle, const double default_buffer) const;

  double CalculateStaticObstacleLatBufferByDynamicLUT(
      const Obstacle& obstacle, const double default_buffer) const;

  void PrepareEmergencyPullOverSweepBufferTracking();

  double ApplyEmergencyPullOverSweepSafetyBuffer(
      const Obstacle& obstacle, const double base_buffer);

  double GetEmergencyPullOverSweepEndSExtraBuffer() const;

  double GetObstaclePerceptionSpeed(const Obstacle& obstacle) const;

  bool IsSweepStaticHysteresisEnabledForObstacle(
      const Obstacle& obstacle) const;

  double GetStaticObstacleSpeedThresholdWithSweepHysteresis(
      const Obstacle& obstacle, const double obstacle_speed) const;

  void PrepareSweepStaticHysteresisFrame();

  void RecordSweptObstacleForStaticHysteresis(
      const Obstacle& obstacle, const double obstacle_speed);

  void FinishSweepStaticHysteresisFrame();

  OccPathPlanningSpeedBand GetOccPathPlanningSpeedBand(
      const double speed) const;

  bool ShouldUseTollGateOccInPathPlanning() const;

  bool HasCurrentFrameScopedTollGateOcc(
      const IndexedList<std::string, Obstacle>& indexed_obstacles);

  void UpdateTollGateOccFreespaceContext(
      const bool has_current_frame_scoped_occ);

  bool ShouldSkipNonOccObstacleSweepInTollGate(
      const Obstacle& obstacle) const;

  void PrepareTollGateInteriorOccConfirmation(const size_t candidate_count);

  void FinalizeTollGateInteriorOccConfirmation();

  void ResetTollGateInteriorOccConfirmation();

  bool IsTollGateInteriorOccConfirmationActive() const;

  double GetTollGateInteriorOccNearestAbsL(
      const Obstacle& obstacle) const;

  int TollGateInteriorOccConfirmFrames(const double nearest_abs_l) const;

  bool IsTollGateNearBoundaryOccInwardIntrusion(
      const Obstacle& obstacle) const;

  bool MatchTollGateInteriorOccConfirmationState(
      const Obstacle& obstacle, size_t* const matched_index) const;

  bool ShouldUseTollGateOccAfterInteriorConfirmation(
      const Obstacle& obstacle);

  bool ShouldUseNonTollGateOccInPathPlanning(const Obstacle& obstacle);

  bool ShouldUseOccInPathPlanning(const Obstacle& obstacle);

  double GetOccObstacleLatBuffer(
      const Obstacle& obstacle, const double default_buffer) const;

  double GetOccObstacleLatBuffer() const;

  void PrepareNonTollGateOccTemporalPolicy(const size_t candidate_count);

  void FinalizeNonTollGateOccTemporalPolicy();

  void ResetNonTollGateOccTemporalPolicy(
      const NonTollOccPolicyResetReason reset_reason);

  bool IsNonTollGateOccSpatiallyValid(const Obstacle& obstacle);

  double MaxFilteredKappaInForwardRange(const double forward_distance) const;

  double GetNonTollGateOccLateralRoi() const;

  bool IsNonTollGateOccWithinLateralRoi(const Obstacle& obstacle) const;

  bool MatchNonTollGateOccTemporalState(
      const Obstacle& obstacle, size_t* const matched_index) const;

  int NonTollGateOccConfirmFrames(
      const OccPathPlanningSpeedBand speed_band) const;

  int NonTollGateOccReleaseHoldFrames(
      const OccPathPlanningSpeedBand speed_band) const;

  void AppendNonTollGateVirtualOccHoldEdges(
      const double obstacle_lon_end_buffer,
      std::vector<ObstacleEdge>* const sorted_obstacles);

  bool PlanningStartPointState(
      const Frame& frame, const ReferenceLineInfo& reference_line_info,
      const PathBound& path_bound,
      std::vector<std::pair<double, double>>* const convergent_abc_bound);

  void RestrictedWithRoadWidth(
    const double s, double* const left, double* const right) const;

  double CalculateTrailerOffset(
    const double l, const double tractor_theta_e, const double trailer_theta_e,
    const double kappa);

  void SmoothPathBound(PathBound* const path_bound);

  bool IsADCInRightTurn();

  bool FindPlatoonLeftTurnAroundPhase(
      const ReferenceLine& reference_line, double* const phase_start_s,
      double* const apex_s) const;

  bool HasStaticObstacleInRange(
      const ReferenceLineInfo& reference_line_info, const double s_begin,
      const double s_end);

  // Returns false only when the PathBound cannot be safely processed because
  // of invalid inputs. A skipped virtual bound is a successful no-op.
  bool ApplyPlatoonTurnAroundVirtualBound(
      const ReferenceLineInfo& reference_line_info,
      std::vector<std::pair<double, double>>* const lane_bounds,
      std::vector<std::pair<double, double>>* const obstacle_bounds);

  void PostProcessBound(
      std::vector<std::pair<double, double>>* const lane_bounds,
      std::vector<std::pair<double, double>>* const obstacle_bounds);

  void AddLaneBoundBufferWhenLaneChangeFollowLeadVehicle(
      double* const left_buffer, double* const right_buffer);

  // Returns whether the free corridor overlaps the lead vehicle path envelope.
  bool BlockCheckInPlatoon(
      const double s, const double free_left_l,
      const double free_right_l) const;

  bool IsLeadVehicleReferenceLine(
      const ReferenceLineInfo& reference_line_info) const;

  bool GetLeadVehicleTailS(
      const ReferenceLine& reference_line, double* const lead_tail_s) const;

  bool ShouldRelaxObstacleLateralBlockByLeadPassage(
      const ReferenceLineInfo& reference_line_info, const double block_s,
      const double available_width, const double required_width) const;

  void BuildLeadVehiclePathEnvelope(const ReferenceLine& reference_line);

  pnc::Box2d GenerateTractorBox (
    const pnc::PathPoint& path_point) const;

  bool IsWithinPathDeciderScopeObstacle(const Obstacle& obstacle);

  void CalLaneChangeInfo();

  void CalLaneChangeTargetObs();

  void CalNudegeBuffer();

 private:
  struct TollGateOccBoundStatePoint {
    double s = 0.0;
    double right_l = 0.0;
    double left_l = 0.0;
    bool right_occ_latched = false;
    bool left_occ_latched = false;
    int right_disappearance_hold_frames = 0;
    int left_disappearance_hold_frames = 0;
    int right_observed_widen_hold_frames = 0;
    int left_observed_widen_hold_frames = 0;
  };

  struct TollGateOccSourceMask {
    std::uint8_t right = 0U;
    std::uint8_t left = 0U;
  };

  struct NonTollOccObservationState {
    double start_s = 0.0;
    double end_s = 0.0;
    double start_l = 0.0;
    double end_l = 0.0;
    int confirmed_frames = 0;
    int release_hold_frames = 0;
    bool confirmed = false;
  };

  struct TollGateInteriorOccConfirmationState {
    enum class Mode {
      kInterior,
      kNearBoundaryInwardIntrusion,
      kReturnAfterInwardIntrusion,
    };

    double start_s = 0.0;
    double end_s = 0.0;
    double start_l = 0.0;
    double end_l = 0.0;
    int confirmed_frames = 0;
    Mode mode = Mode::kInterior;
  };

  struct SweepStaticHysteresisState {
    std::string id;
    int swept_frames = 0;
    int exit_frames = 0;
    bool active = false;
  };

  struct EmergencyPullOverSweepBufferState {
    std::string id;
    double initial_buffer = 0.0;
  };

  double adc_frenet_s_ = 0.0;
  double adc_frenet_sd_ = 0.0;
  double adc_frenet_l_ = 0.0;
  double adc_frenet_ld_ = 0.0;
  double trailer_start_s_ = 0.0;

  double adc_width_ = 0.0;
  double adc_length_ = 0.0;

  double s_range_start_ = 0.0;
  double s_range_end_ = 0.0;
  double s_resolution_ = 0.0;
  
  bool left_lane_bound_soft_ = true;
  bool right_lane_bound_soft_ = true;

  std::vector<double> filted_kappas_;

  std::pair<double, double> adc_s_occ_;
  std::pair<double, double> adc_l_occ_;

  PathBoundDeciderConfig task_config_;

  pnc::MeanFilter bound_filter_;
  
  double lead_vehicle_s_;
  PathBound lead_vehicle_sl_;
  
  // lane change obstalce info 
  std::string lane_change_target_obstacle_id_ = "";
  bool is_last_status_lane_change_ = false;
  double lane_change_status_cancle_delay_time_thr_ = 2.0; //s
  double lance_change_cancle_time_ = 0.0;

  double nudge_obstacle_l_buffer_additional_ = 0.0;
  bool limit_nudge_additional_buffer_by_borrow_side_dynamic_obstacle_ = false;

  std::vector<SweepStaticHysteresisState> sweep_static_hysteresis_states_;
  std::vector<SweepStaticHysteresisState> sweep_static_hysteresis_next_states_;
  bool enable_sweep_static_hysteresis_this_frame_ = false;
  bool has_active_sweep_static_hysteresis_state_ = false;
  std::vector<EmergencyPullOverSweepBufferState>
      emergency_pull_over_sweep_buffer_states_;
  bool emergency_pull_over_sweep_buffer_active_ = false;

  // Reuse cross-frame state and source storage to avoid hot-path allocations.
  std::vector<TollGateOccBoundStatePoint> toll_gate_occ_bound_state_;
  std::vector<TollGateOccBoundStatePoint> toll_gate_occ_next_bound_state_;
  std::vector<TollGateOccSourceMask> toll_gate_occ_source_masks_;
  std::string toll_gate_occ_reference_line_id_;
  double toll_gate_occ_previous_start_s_ = 0.0;
  double toll_gate_occ_previous_adc_s_ = 0.0;
  bool toll_gate_occ_state_valid_ = false;
  bool toll_gate_occ_freespace_context_active_ = false;
  double toll_gate_occ_freespace_context_lost_start_s_ =
      std::numeric_limits<double>::quiet_NaN();
  std::vector<TollGateInteriorOccConfirmationState>
      toll_gate_interior_occ_states_;
  std::vector<TollGateInteriorOccConfirmationState>
      toll_gate_interior_occ_next_states_;
  std::vector<bool> toll_gate_interior_occ_state_matched_;
  size_t toll_gate_occ_skip_count_ = 0U;
  mutable double toll_gate_occ_target_l_ema_ = 0.0;
  mutable bool toll_gate_occ_target_l_ema_valid_ = false;
  std::vector<TollGateAvmBoundarySample> toll_gate_avm_boundary_samples_;
  std::vector<std::pair<double, double>>
      toll_gate_occ_recenter_boundary_;
  double toll_gate_avm_ego_s_ = 0.0;
  bool toll_gate_avm_constraint_valid_ = false;
  bool toll_gate_avm_left_center_coverage_ = false;
  bool toll_gate_avm_right_center_coverage_ = false;
  mutable bool toll_gate_avm_center_suppression_active_ = false;
  // Current AVM observations pass the four-point narrow-corridor gate.
  bool has_toll_gate_bilateral_constraint_ = false;
  mutable bool toll_gate_avm_center_ramp_valid_ = false;
  mutable double toll_gate_avm_center_ramp_previous_ego_s_ = 0.0;
  mutable double toll_gate_avm_center_ramp_distance_ = 0.0;
  mutable bool toll_gate_avm_center_l_ema_valid_ = false;
  mutable double toll_gate_avm_center_l_ema_ = 0.0;

  std::vector<NonTollOccObservationState> non_toll_occ_states_;
  std::vector<NonTollOccObservationState> non_toll_occ_next_states_;
  std::vector<bool> non_toll_occ_state_matched_;
  std::string non_toll_occ_reference_line_id_;
  double non_toll_occ_previous_adc_s_ = 0.0;
  bool non_toll_occ_state_valid_ = false;
  bool non_toll_occ_policy_active_ = false;
  double non_toll_occ_policy_speed_band_debug_ = 0.0;
  double non_toll_occ_policy_reset_reason_debug_ = 0.0;
  size_t non_toll_occ_policy_candidate_count_ = 0U;
  size_t non_toll_occ_policy_confirmed_count_ = 0U;
  size_t non_toll_occ_policy_pending_count_ = 0U;
  size_t non_toll_occ_policy_hold_count_ = 0U;
  size_t non_toll_occ_policy_virtual_hold_edge_count_ = 0U;
  size_t non_toll_occ_policy_lateral_roi_reject_count_ = 0U;
  double non_toll_occ_policy_max_forward_kappa_debug_ = 0.0;
  double non_toll_occ_policy_lateral_roi_debug_ = 0.0;

  PathBoundBlockingResult last_init_obstacle_blocking_result_;
  mutable PathBoundBlockingResult last_check_blocking_result_;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_DECIDERS_PATH_BOUND_DECIDER_PATH_BOUND_DECIDER_H_
