/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_WORLD_PREDICTION_OBSTACLE_UTILS_H_
#define SAFETY_GUARDIAN_COMMON_WORLD_PREDICTION_OBSTACLE_UTILS_H_

#include <cstddef>
#include <cstdint>

#include "common/config/safety_guardian_config.h"
#include "common/types/ego_state.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

// Spatial alignment only: rotate vectors and transform all measured/predicted
// geometry without advancing obstacle motion or changing trajectory times.
void AlignPredictionObstacleToEgo(const EgoState& source, const EgoState& ego,
                                  WorldModelObstacle* obstacle);

// Advance an ego-aligned measurement by dt_sec of its own motion, as planning
// AlignPredictionTime/AlignToPlanningTime: center and contour move at constant
// velocity; prediction times shift by -dt_sec with t=0 interpolated. Records
// the applied offset in time_alignment_*. Returns false and leaves the
// obstacle unchanged for dt_sec <= 0 or non-finite input.
bool AdvancePredictionObstacleTime(double dt_sec, WorldModelObstacle* obstacle);

// Read an already selected trajectory. Interpolates pose; never reselects or
// performs a new velocity/acceleration prediction. Endpoints are clamped.
bool SampleSelectedPredictionTrajectory(
    const WorldModelObstacle::PredictionTrajectory& trajectory, double time_sec,
    WorldModelObstacle::TrajectoryPoint* point);

// PerceptionObstacle.fusion_state bitmask: 1=fuod, 2=radar, 4=lod, 8=occ,
// 16=v2v, 32=camera.
// Exact 8 (OCC only) and 10 (OCC|radar) are ingested as OCC polygons from
// prediction and skipped as prediction obstacles.
bool IsPredictionOccConsumedFusionState(int32_t fusion_state);

// PerceptionObstacle.message_source: 0=社会障碍物, 1=领航车(v2v)/感知保持,
// 2=领航车(both). When HNP_CONTROL (status==3), values 1/2 are deferred to the
// platoon channel (dropped from processed prediction and prediction->OCC
// ingest). Outside HNP_CONTROL they are treated as social obstacles.
bool IsLeadVehicleMessageSource(uint32_t message_source);

// True when the obstacle is labeled static, or both current speed and predicted
// displacement stay within the given thresholds.
bool IsStaticPredictionObstacle(const WorldModelObstacle& obstacle,
                                double static_speed_threshold_mps,
                                double static_displacement_threshold_m);

// UNKNOWN(0) / STATIONARY(1) use constant native velocity from the current state;
// other maneuver types keep the prediction polyline.
bool UsePredictionTrajectoryByManeuver(uint32_t maneuver_type);

// Samples p(t)=p+native_v*t, with constant speed/direction and zero acceleration.
// A stationary native velocity keeps the current body heading.
WorldModelObstacle::PredictionTrajectory BuildKinematicTrajectory(
    const WorldModelObstacle& obstacle, double horizon_sec,
    uint32_t maneuver_type, double sample_dt_sec = 0.5);

// Front-corridor longitudinal constant deceleration along lon_ca_heading.
// Speeds are clamped to >= 0 (no reverse). Uses obstacle.lon_ca_* fields.
WorldModelObstacle::PredictionTrajectory BuildLongitudinalCATrajectory(
    const WorldModelObstacle& obstacle, double horizon_sec,
    double sample_dt_sec = 0.2);

// True when obstacle is ahead in the soft-TTC-style front corridor and
// kalman longitudinal speed along path_heading is forward.
bool EvaluateLonCaCorridorCandidate(const WorldModelObstacle& obstacle,
                                    double ego_front_offset_m,
                                    double ego_half_width_m,
                                    const PredictionObstacleCollisionConfig& config,
                                    double* a_lon_mps2, double* v_lon_mps);

// Enter/exit hysteresis for R1. Writes obstacle.lon_ca_* when active.
void UpdateLonCaGate(const PredictionObstacleCollisionConfig& config,
                     bool corridor_ok, double a_lon_mps2, double v_lon_mps,
                     double path_heading, bool* gate_active,
                     std::size_t* enter_streak, std::size_t* exit_streak,
                     WorldModelObstacle* obstacle, bool new_sample = true);

// Rewrites prediction_trajectories in place per UsePredictionTrajectoryByManeuver.
void ApplyPredictionTrajectorySourcePolicy(WorldModelObstacle* obstacle,
                                           double horizon_sec);
// Shared by collision evaluation and debug/pause-time visualization.
// When obstacle.lon_ca_active, returns kinematic_ca_lon and overrides History Fit.
std::vector<WorldModelObstacle::PredictionTrajectory> SelectCollisionTrajectories(
    const WorldModelObstacle& obstacle, const PredictionObstacleCollisionConfig& config,
    std::string* source, std::string* reason);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_WORLD_PREDICTION_OBSTACLE_UTILS_H_
