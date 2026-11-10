/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_ROAD_DEPARTURE_CHECK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_ROAD_DEPARTURE_CHECK_H_

#include <cstddef>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/frame/frame.h"
#include "common/world/leader_boundary_untrust.h"
#include "tasks/risk/planning/planning_monitor_check.h"

namespace deepway {
namespace safety_guardian {

class PlannerRoadDepartureCheck {
 public:
  PlannerRoadDepartureCheck() = default;

  void Reset();
  // predicted_body_buffer_m: ego_geometry.collision_buffer_m, already baked
  // into the yaw-rate predicted body corners. With
  // config.road_departure_predicted_deduct_body_buffer it is subtracted from the
  // predicted margins and the reported exceed so the comparison uses the true
  // body outline. Pass 0 to keep the legacy inflated-corner behaviour.
  //
  // planning_body_buffer_m: the buffer baked into
  // ego_model().PlanningEgoPredictedTrajectory(), i.e.
  // PlanningEgoCollisionBufferM() = ego_geometry.collision_buffer_m +
  // planning_ego_buffer_add_m(speed). It is larger than
  // predicted_body_buffer_m, so it must be passed in explicitly: deducting only
  // collision_buffer_m would leave the planning channel 0.1 m more sensitive
  // than the yaw-rate channel. <0 falls back to predicted_body_buffer_m.
  PlanningMonitorCheckResult Check(const Frame& frame,
                                   const PlanningMonitorConfig& config,
                                   double ego_half_width_m,
                                   double predicted_body_buffer_m,
                                   double planning_body_buffer_m = -1.0);

  // LEAD-crossed boundary untrust evaluated by the last Check(). Reported by
  // PlanningMonitorTask through the road_departure debug block so a missed
  // alarm can be explained without re-deriving the geometry.
  const BoundaryUntrustWindow& leader_untrust() const {
    return leader_untrust_;
  }

 private:
  struct BoundaryHit {
    const WorldModelLaneLine* lane = nullptr;
    const WorldModelOccPolygon* guardrail = nullptr;
    int side = 0;
  };
  static void AddBoundaryHit(const BoundaryHit& hit,
                            std::vector<BoundaryHit>* hits);
  // Broad phase over the physical road boundaries. The body AABB is the union
  // of the current body, the yaw-rate predicted horizon and `extra_trajectory`
  // (the planning trajectory) when given, so one candidate set serves both
  // trajectory evaluations.
  std::vector<BoundaryHit> CollectBoundaryCandidates(
      const Frame& frame, const PlanningMonitorConfig& config,
      double ego_half_width_m,
      const EgoPredictedTrajectory* extra_trajectory) const;
  bool EvaluateLaneBoundary(const Frame& frame,
                            const PlanningMonitorConfig& config,
                            double ego_half_width_m, std::string* side,
                            double* exceed_m,
                            std::vector<BoundaryHit>* hits) const;
  bool EvaluateFreespace(const Frame& frame,
                         const PlanningMonitorConfig& config,
                         double ego_half_width_m, std::string* side,
                         double* exceed_m) const;
  bool EvaluateOccGuardrail(const Frame& frame,
                            const PlanningMonitorConfig& config,
                            double ego_half_width_m, std::string* side,
                            double* exceed_m,
                            std::vector<BoundaryHit>* hits) const;
  // Predict future road departure from the yaw-rate predicted trajectory.
  // Boundaries are admitted by the current/predicted body bounds, independently
  // of the current-body alarm. For each future sample the body corners (tractor, plus
  // trailer on the matching lateral side) are checked. OCC guardrail
  // (type=3/sub_type=28) polylines are only consulted when
  // config.road_departure_predicted_occ_guardrail_enabled is true (default
  // off, to avoid OCC-noise-driven ELKA). Freespace is intentionally NOT
  // used here.
  // Reports the earliest TTC where departure is detected, together with the
  // detector that fired ("predicted_lane_boundary" or
  // "predicted_occ_guardrail").
  bool EvaluatePredictedDeparture(const Frame& frame,
                                  const PlanningMonitorConfig& config,
                                  const std::vector<BoundaryHit>& hits,
                                  double ego_half_width_m,
                                  double predicted_body_buffer_m,
                                  std::string* side, double* exceed_m,
                                  double* ttc_sec, std::string* source) const;

  // Shared corner/boundary evaluation for any timed ego trajectory. Returns
  // the earliest sample that puts a body corner within
  // road_departure_upgrade_margin_m of a physical boundary on the admitted
  // side. `deductible_buffer_m` is the inflation already baked into the sample
  // polygons and is removed from the corner before the comparison (0 keeps the
  // legacy inflated-corner semantics). Both the yaw-rate channel and the
  // planning-trajectory cross-check go through here so the two verdicts are
  // directly comparable.
  //
  // `max_ttc_sec` bounds the samples that may produce a hit. The yaw-rate
  // channel reports through road_departure_prediction_report_ttc_sec, so it
  // passes 1e9 here and keeps its existing outside-of-window behaviour. The
  // planning channel must use the same window: its trajectory spans the full
  // ego horizon (4 s), and an unhit boundary at 2.5~4 s used to be enough to
  // report plan risk, which systematically weakened the cross-check. <=0 means
  // no window.
  //
  // `max_abs_sample_x_m` is the boundary-sampling x fallback window: when a
  // corner's x is not covered by a hard boundary segment, the y of the nearest
  // hard point within this distance is borrowed. The yaw-rate channel passes
  // road_departure_max_abs_sample_x_m (legacy); the plan cross-check passes
  // road_departure_plan_max_abs_sample_x_m so a corner cannot borrow a curb's
  // y across a long virtual stretch it will never reach in that posture.
  bool EvaluateTrajectoryDeparture(const EgoPredictedTrajectory& trajectory,
                                   const Frame& frame,
                                   const PlanningMonitorConfig& config,
                                   const std::vector<BoundaryHit>& hits,
                                   double ego_half_width_m,
                                   double deductible_buffer_m,
                                   double max_abs_sample_x_m,
                                   double max_ttc_sec, std::string* side,
                                   double* exceed_m, double* ttc_sec,
                                   std::string* source) const;

  std::size_t consecutive_hit_frames_ = 0;
  BoundaryUntrustWindow leader_untrust_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_ROAD_DEPARTURE_CHECK_H_
