/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_ROAD_DEPARTURE_CHECK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_ROAD_DEPARTURE_CHECK_H_

#include <cstddef>
#include <vector>

#include "common/config/safety_guardian_config.h"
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
  PlanningMonitorCheckResult Check(const Frame& frame,
                                   const PlanningMonitorConfig& config,
                                   double ego_half_width_m,
                                   double predicted_body_buffer_m);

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
  std::vector<BoundaryHit> CollectPredictedBoundaryCandidates(
      const Frame& frame, const PlanningMonitorConfig& config,
      double ego_half_width_m) const;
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

  std::size_t consecutive_hit_frames_ = 0;
  BoundaryUntrustWindow leader_untrust_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_ROAD_DEPARTURE_CHECK_H_
