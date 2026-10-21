/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef PLANNING_TASKS_DECIDERS_EUDM_FORWARD_SIMULATION_FORWARD_SIMULATION_H_
#define PLANNING_TASKS_DECIDERS_EUDM_FORWARD_SIMULATION_FORWARD_SIMULATION_H_

#include <cmath>
#include <memory>
#include <string>
#include <unordered_map>
#include <Eigen/Dense>

#include "common/frame/frame.h"
#include "common/planning_internal/planning_internal.h"
#include "eudm.pb.h"
#include "planning_task_config.pb.h"
#include "tasks/deciders/eudm/safety_checker/safety_checker.h"
#include "vehicle_signal.pb.h"

namespace deepway {
namespace planning {

// Compute the minimum distance from the front two corners of box1 to the
// edges of box2, measured along box1's heading direction.  For each front
// corner of box1, a ray is cast along box1's heading; the intersection of
// each ray with each edge of box2 is computed, and the minimum distance
// (t >= 0) is returned.  Returns +infinity if no intersection is found
// (i.e., box2 is behind box1 or completely to the side).
double FrontDistanceAlongHeading(const pnc::Box2d& box1,
                                 const pnc::Box2d& box2);

// Check if box2 is directly in front of box1 along box1's heading direction.
// Returns true if box2 is ahead of box1 (front of box1 projected forward
// intersects box2), false otherwise.
bool IsObstacleInFront(const pnc::Box2d& box1,
                        const pnc::Box2d& box2,
                        double tolerance = 0.0);

// Check if box2 is longitudinally ahead of box1 along box1's heading
// direction, ignoring lateral position.  Returns true if the maximum forward
// projection of box2's corners onto box1's heading direction is greater than
// box1's half-length (i.e., at least part of box2 is ahead of box1's front
// edge).
bool IsObstacleAhead(const pnc::Box2d& box1,
                      const pnc::Box2d& box2);

// Check if the obstacle's initial bounding box has at least one corner that
// projects at least min_dist ahead of the ego's rear edge in the ego's
// heading direction.
bool IsObstacleAheadOfEgoRear(const pnc::Box2d& obst_init_box,
                               const pnc::Box2d& ego_init_box,
                               double min_dist = 2.0);

class ForwardSimulation {
 public:
  // Longitudinal state vector: [rear_bumper_s, v, a]
  using LonState = Eigen::Vector3d;
  // Vehicle model state vector: [x, y, theta, v]
  using State = Eigen::Vector4d;
  // Vehicle model control vector: [a, delta]
  using Control = Eigen::Vector2d;

  struct ObstacleInfo {
    std::string obst_id;
    SLBoundary sl_boundary;
    SLBoundary init_sl_boundary;
    pnc::Box2d init_box;
    pnc::Box2d bounding_box;
    bool is_ego;
    bool is_lead_vehicle = false;
    int sub_type = 0;
    bool is_truck_trailer_pair = false;
    std::string truck_trailer_leading_id;
    bool is_static = false;
    double length;
    double width;
    double wheel_base;
    CandidateTrajectoryPoint pt;
    // Speed of the obstacle at the start of the simulation (the speed it has
    // when the obstacle group is built), kept unchanged during the forward
    // simulation.
    double init_v = 0.0;
    std::vector<CandidateTrajectoryPoint> prediction_traj;
    // Pre-converted from prediction_traj at construction to avoid repeated
    // reserve+push_back(path_point()) loops on every simulation step.
    std::vector<pnc::PathPoint> cached_path;
    // Length of the predicted path (m); simulated motion beyond it is
    // extrapolated.
    double pred_path_length = 0.0;
    ObstacleInfo() = default;
    ObstacleInfo(const std::string& _obst_id, const SLBoundary& _sl_boundary,
                 pnc::Box2d& _bounding_box, bool _is_ego, double _length,
                 double _width, double _wheel_base, CandidateTrajectoryPoint _pt,
                 bool _is_lead_vehicle = false,
                 const std::vector<CandidateTrajectoryPoint>& _prediction_traj = {},
                 int _sub_type = 0)
        : obst_id(_obst_id),
          sl_boundary(_sl_boundary),
          bounding_box(_bounding_box),
          is_ego(_is_ego),
          is_lead_vehicle(_is_lead_vehicle),
          sub_type(_sub_type),
          length(_length),
          width(_width),
          wheel_base(_wheel_base),
          pt(_pt),
          init_v(_pt.v()),
          prediction_traj(_prediction_traj) {
      cached_path.reserve(prediction_traj.size());
      for (const auto& tp : prediction_traj) {
        if (!cached_path.empty()) {
          pred_path_length +=
              std::hypot(tp.path_point().x() - cached_path.back().x(),
                         tp.path_point().y() - cached_path.back().y());
        }
        cached_path.push_back(tp.path_point());
      }
    }
  };

  // A collision recorded while forward-simulating a platoon action sequence
  // whose layers 1..N-1 are all PLATOON_FOLLOWING / MODERATE.  Reused in the
  // platoon conservative forward simulation as an extra, ego-only virtual
  // obstacle.
  struct PlatoonCollisionRecord {
    bool valid = false;
    std::string obst_id;
    int collision_idx = -1;         // trajectory index of the collision
    double t_collision = 0.0;       // simulation time of the collision
    double x = 0.0;                 // obstacle pose at the collision
    double y = 0.0;
    double theta = 0.0;
    double length = 0.0;
    double width = 0.0;
    double v = 0.0;                 // obstacle speed at the collision
    double a = 0.0;                 // obstacle accel at the collision
    std::vector<CandidateTrajectoryPoint> obs_traj;  // simulated obst traj
  };

  // Virtual obstacle derived from the collision record.  It keeps the speed of
  // the recorded trajectory point (not static) and is active only for
  // t < t_active_until, and only for the ego.
  struct VirtualObstacle {
    bool valid = false;
    std::string obst_id;
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
    double length = 0.0;
    double width = 0.0;
    double v = 0.0;
    double a = 0.0;
    double t_active_until = 0.0;
  };

  ForwardSimulation(
      const ForwardSimulationConfig& config,
      const std::shared_ptr<PlanningInternal>& internal);
  ~ForwardSimulation() = default;

  bool ClosedLoopSimulate(Frame* const frame);

 public:
  bool ConstructFutures(Frame* const frame);

  bool SimulateOneFuture(Frame* const frame, Future* const future);

 private:
  bool SimulationInit(Frame* const frame);

  bool PrepareSimScenario(Frame* const frame, EudmScenario* const scenario);

  // 预测轨迹在 t 时刻的位置，t 不在轨迹时间范围内返回 false、不写出参
  static bool PredictionXYAt(const std::vector<CandidateTrajectoryPoint>& traj,
                             const double t, double* const x, double* const y);

  void GetSimTimeSteps(const DcpAction& action,
                       std::vector<double>* const dt_steps);

  void SetEgoSimulationParams(EudmScenario* const scenario,
                              const DcpAction& action,
                              IdmConfigs* const idm_params,
                              PurePursuitConfigs* const pp_params);

  void InsertEgoToObstGroups(
      Frame* const frame, EudmScenario* const scenario);

  void SortObstaclesOnEachLane();

  void FindGapVehicles(
      Frame* const frame, EudmScenario* const scenario,
      const DcpAction& action,
      std::string* gap_front_id, std::string* gap_rear_id,
      std::string* gap_lane_id = nullptr);

  // 自车车道上、自车前方不远处（纵向间隙 < 30m）、明显慢于自车规划起点速度、且慢于加塞车（cut_in_v，传负值则不检查该项）的最近社会车辆（阻挡慢车）。
  // 返回其 id（无则空串），out_speed 输出其速度。领航车、自车、静态/行人/锥桶都不算。用于加塞改判的追及判定（FindGapVehicles）。
  std::string FindEgoLaneSlowVehicle(
      Frame* const frame, const pnc::Box2d& ego_box,
      const std::shared_ptr<ReferenceLineInfo>& target_ref_line,
      const std::string& target_lane_id, const std::string& lead_id,
      double cut_in_v, double* out_speed, double* out_longi);

  // 加塞追及判定（FindGapVehicles 改判触发条件调用）：窗口内终点位置比较——自车以前瞻速度 + 舒适加速度上限推进，
  // 前方有阻挡慢车时终点被限制在“慢车终点位置 − 安全距离”以内；加塞车保持速度推进。
  // 窗口结束时与加塞车的剩余距离满足“明显缩短（≥ kCatchUpCloseRatio×当前落后量，比例与窗口无关）”
  // 或“绝对贴近（≤ 允许剩余距离 = min_ego_to_cut_in_dist × kCatchUpCloseRatio × 窗口比例）”任一即判为可追上（返回 false），
  // 否则返回true（改判 gap front 为加塞车，自车跟到其后方）。
  // min_ego_to_cut_in_dist：调用处算好的“自车明显落后加塞车”基准距离。
  // ego_lane_slow_v / ego_lane_slow_dist：自车道前方阻挡慢车的速度（无阻挡传负值）及其与自车的纵向间距。
  bool GapCutInCatchUpInfeasible(
      const ObstacleInfo& cut_in_obst, double lag_dist,
      double min_ego_to_cut_in_dist, double ego_v,
      double action_remaining_time, double ego_lane_slow_v,
      double ego_lane_slow_dist,
      const EudmScenario* const scenario) const;

  // Determine the reference line on which the gap should be looked up for a
  // given action. For lane change actions, uses the target lane (current
  // behavior). For follow mode (PLATOON_FOLLOWING), if the ego is changing
  // lanes (per LeadVehicle's lane_change_direction) uses the lane in that
  // direction; otherwise if lead and ego are not on the same lane uses the
  // lead vehicle's lane.
  std::shared_ptr<ReferenceLineInfo> GetGapReferenceLine(
      Frame* const frame, const DcpAction& action, const pnc::Vec2d& ego_xy);

  // 拓扑上相邻的车道实际可能隔得很远（分流、地图缺车道），等空档的偏移按
  // 紧邻算，会把跟踪线放到两条车道中间。规划起点离它的车道线超过一个车道宽
  // 就不当空档车道，返回空。按起点判，整帧各步结论一致，不会推演到一半才
  // 因车道汇拢触发。
  static std::shared_ptr<ReferenceLineInfo> ReachableGapLane(
      const std::shared_ptr<ReferenceLineInfo>& ref_line,
      const pnc::Vec2d& start_xy);

  // Lane id of the lead vehicle from obstacle_groups_ (empty if not found).
  std::string FindLeadVehicleLaneId();

  // Lane id of the ego's nearest reference line excluding the platoon lane.
  std::string FindEgoLaneId(Frame* const frame, const pnc::Vec2d& ego_xy);

  void ApplyGapBasedPlanning(
      const std::string& gap_front_id, const std::string& gap_rear_id,
      const std::string& gap_lane_id,
      const std::vector<pnc::PathPoint>& target_path,
      const State& init_state,
      const std::shared_ptr<ReferenceLineInfo>& target_ref_line,
      const DcpAction& action, EudmScenario* const scenario,
      Frame* const frame,
      const std::vector<pnc::PathPoint>** path_ptr,
      double* lat_track_offset = nullptr,
      const std::pair<std::string, LonState>& ego_leading_vehicle
          = std::pair<std::string, LonState>("", LonState(0, 0, 0)));

  bool PropagateOneAction(
      std::vector<double>& dt_steps, Frame* const frame, 
      const DcpAction& action, EudmScenario* const scenario,
      std::vector<std::string>* front_continue_skip_ids = nullptr,
      bool record_platoon_collision = false);

  // True if every layer 1..N-1 of the action sequence is the given
  // lateral/longitudinal pair (e.g. PLATOON_FOLLOWING + MODERATE,
  // LANE_KEEPING + CONSERVATIVE).  Layer 0 is the ongoing action and is
  // ignored.
  static bool IsLatLonSequence(const ActionSequence& action_sequence,
                               EudmLatAction lat_action,
                               EudmLonAction lon_action);

  // Record a collision detected while forward-simulating a platoon-moderate
  // action sequence.  Only the earliest collision is kept.
  void RecordPlatoonCollision(int obst_index, int step_index,
                              EudmScenario* const scenario);

  // Build the virtual obstacle from the recorded platoon-moderate collision.
  // Called once, after the platoon-moderate forward simulations and before
  // the platoon-conservative ones.
  void BuildVirtualObstacle();

  // Merge the active virtual obstacle into the ego's leading vehicle.  The
  // virtual obstacle only affects the ego (it is never added to
  // obstacle_groups_ / key_obstacles), is applied only for PLATOON_FOLLOWING
  // with a CONSERVATIVE longitudinal action, and is active only for
  // t < t_active_until.
  void ApplyVirtualObstacle(const DcpAction& action,
                            const CandidateTrajectoryPoint& ego_pt,
                            Frame* const frame,
                            std::pair<std::string, LonState>* leading_vehicle);

  // EgoAgentForwardSimOneStep outputs the ego's current leading vehicle id
  // via ego_leading_id (may be empty when no leading vehicle is found).
  bool EgoAgentForwardSimOneStep(
      double dt, Frame* const frame, const IdmConfigs& idm_params,
      const PurePursuitConfigs& pp_params,
      const std::shared_ptr<ReferenceLineInfo>& target_ref_line,
      const DcpAction& action, EudmScenario* const scenario,
      const std::string& gap_front_id, const std::string& gap_rear_id,
      const std::string& gap_lane_id,
      std::string* ego_leading_id);

  // OtherAgentsForwardSimOneStep takes the ego's leading vehicle id computed
  // by EgoAgentForwardSimOneStep as an input (ego_leading_id).
  bool OtherAgentsForwardSimOneStep(double sim_dt, Frame* const frame,
                                    EudmScenario* const scenario,
                                    const std::string& ego_leading_id,
                                    const std::string& gap_rear_id = "");

  // use_path_theta: pass true only when target_path stores a trustworthy
  // heading in its points (the ego's reference-line path). Obstacles keep the
  // geometric tangent, because their prediction trajectories carry the box
  // yaw, which can be 180 deg off the motion direction.
  bool PropagateOneStep(double sim_dt, IdmConfigs& idm_params,
                        const PurePursuitConfigs& pp_params,
                        double wheel_base,
                        const State& init_state,
                        const std::vector<pnc::PathPoint>& target_path,
                        const LonState& leading_state,
                        Control* const last_control, State* const next_state,
                        bool use_cacc = false,
                        double lat_track_offset = 0.0,
                        const std::string& leading_id = "",
                        double perception_acc = 0.0,
                        bool protection_collision = false,
                        bool is_rear = false,
                        bool is_cacc_forward = false,
                        bool use_path_theta = false,
                        bool platoon_only = false,
                        const std::string& lc_avoid_target_id = "");

  // Closest social vehicle on the lane-change side (side_sign: +1 left,
  // -1 right), judged from the obstacles' init_box.  Returns nullptr if none
  // is found; the box-to-box distance is returned via best_dist.
  const ObstacleInfo* FindNearestLcSideObstacle(
      const pnc::Box2d& ego_box, double side_sign,
      double* best_dist) const;

  // Lane-change side avoidance: build a straight path along the social
  // vehicle's heading and return the PurePursuit steer angle that steers least
  // toward it (lateral offset = obstacle half width + ego half width + 1.0 m).
  // lc_avoid_target_id is the obstacle id from EgoAgentForwardSimOneStep,
  // looked up in obstacle_groups_; empty means no avoidance.
  double ComputeLcObstacleAvoidanceSteerAndAcc(
      const State& init_state,
      double original_steer_angle, double wheel_base,
      const PurePursuitConfigs& pp_params, double* desired_acc,
      const std::string& lc_avoid_target_id = std::string()) const;

  void LimitLongitudinalControl(double dt, double velocity,
                                double steer_angle, double wheel_base,
                                double last_acc, double* const desired_acc,
                                double min_jerk, double min_acc);
  void LimitLateralControl(double dt, double velocity, double last_steer_angle,
                           double* const steer_angle);

  // Same as LimitLateralControl but without the SteerAngleRateLimit rate
  // clamping.  Used when use_cacc=false in PropagateOneStep.
  void LimitLateralControlNoRate(double dt, double velocity,
                                  double last_steer_angle,
                                  double* const steer_angle);

  double SteerAngleRateLimit(double velocity, double steer_ratio) const;

  const std::shared_ptr<ReferenceLineInfo> GetTargetRefLine(
      const DcpAction& action, Frame* const frame);

  bool FindEgosLeadingVehicle(
      Frame* const frame, const CandidateTrajectoryPoint& initial_point,
      const std::shared_ptr<ReferenceLineInfo>& target_ref_line,
      const DcpAction& action,
      std::pair<std::string, LonState>* const leading_vehicle,
      EudmScenario* const scenario = nullptr);

  bool FindLeadVehicleOnLeaderRefLine(
      Frame* const frame, const CandidateTrajectoryPoint& initial_point,
      std::pair<std::string, LonState>* const leading_vehicle,
      const std::string& lc_avoid_target_id = std::string(),
      bool platoon_only = false);

  void FindObstsLeadingVehicle(size_t index,
                               const std::vector<ObstacleInfo>& obst_vec,
                               const std::shared_ptr<ReferenceLineInfo>& current_ref_line,
                               LonState* const leading_lon_state,
                               std::string* const leading_id = nullptr);

  bool FindObstsLeadingVehicleProtection(
      size_t index, const std::vector<ObstacleInfo>& obst_vec,
      const std::shared_ptr<ReferenceLineInfo>& current_ref_line,
      const std::string& ego_leading_id);

  // Detect cut-in (sudden leading-vehicle distance drop > 5 m, or the leading
  // vehicle id changes) and adapt time-headway / safe-distance to prevent
  // aggressive deceleration, with gradual linear recovery over 3 s.  Also
  // computes relaxed min_jerk and min_acc with the same recovery mechanism for
  // LimitLongitudinalControl.
  void ApplyCutInAdaptation(double sim_dt, const LonState& leading_state,
                            const State& init_state, double *thw_factor, double *safe_dist_factor,
                            double* min_jerk, double* min_acc,
                            const std::string& leading_id = "");

  // Generate a default backup future: deceleration-to-stop trajectory
  // along the platoon leader's reference line with max jerk and deceleration.
  void GenerateBackupFuture(Frame* const frame);

  // Update sharp/U-turn scenario state: lock on detection conditions
  // (heading diff vs lead > 80 deg at low speed OR curvature radius < 100 m
  // at low speed), unlock after recovery conditions (heading error < threshold
  // AND lateral dist to leader ref line < 0.4 m) hold for 10 consecutive frames.
  void UpdateSharpTurnState(Frame* const frame);

  bool PrecomputeLeadVehicle(Frame* const frame, EudmScenario* const scenario);

  bool IsObstacleOnLane(
    const std::string& lane_id,
    const std::vector<ProjectInfo>& project_infos);

  ProjectInfo FindObstacleProjectionInfo(
      const std::string& lane_id,
      const std::vector<ProjectInfo>& project_infos);

  double WheelBaseEstimation(double length);


 private:
  ForwardSimulationConfig config_;
  std::shared_ptr<PlanningInternal> internal_;
  std::vector<Future> futures_;
  std::unique_ptr<SafetyChecker> safety_checker_ptr_;

  // Platoon moderate -> conservative virtual obstacle: the earliest collision
  // recorded during the platoon-moderate forward simulation, and the single
  // virtual obstacle derived from it (used during the platoon-conservative
  // simulation).
  PlatoonCollisionRecord platoon_moderate_collision_;
  VirtualObstacle active_virtual_obstacle_;

  CandidateTrajectoryPoint plannig_start_point_;
  double wheel_base_ = 0.0;

  // Cut-in detection: track previous leading vehicle distance for sudden
  // drop detection (>5m → new vehicle cut in).  Thread-local to avoid
  // data races when multiple futures are simulated in parallel.
  static thread_local double last_leading_s_;
  static thread_local bool cut_in_active_;
  static thread_local double cut_in_duration_;
  static thread_local bool braking_comfort_;
  // Whether a pedestrian was detected as the ego's leading vehicle at any step
  // of the current future.  Once true, the ego must not accelerate for all
  // remaining steps of this future.
  static thread_local bool pedestrian_ahead_;
  // Lateral track offset for gap-based planning: once a non-zero value is
  // computed during the simulation steps of an action, all subsequent steps
  // reuse it without recomputation.  Reset to 0 in SimulationInit each
  // planning cycle.
  static thread_local double lat_track_offset_;
  
  // Dedicated state / timer for a cut-in detected at the very first state
  // (lay1 first step) of the previous forward simulation, keyed by the
  // lateral behavior (EudmLatAction ordinal), mirroring
  // last_lay1_first_step_leading_id_/s_.  Only handled inside the lay1
  // first-step condition; the actual recovery is carried by the shared
  // cut_in_active_/cut_in_duration_ mechanism.
  static std::unordered_map<int, bool> first_step_cut_in_active_;
  static std::unordered_map<int, double> first_step_cut_in_duration_;
  // Whether the leading vehicle (min of immediate leader and platoon leader)
  // is faster than ego.  Set and consumed by ApplyCutInAdaptation.
  static thread_local bool leading_vehicle_faster_;
  // Id of the previously tracked leading vehicle.  Used by ApplyCutInAdaptation
  // to detect cut-in when the leading vehicle id changes (a different vehicle
  // became the leader, e.g. a car merged into the lane ahead of ego).
  static thread_local std::string last_leading_id_;

  // Sharp/U-turn scenario detection: once locked (heading diff > 80 deg at
  // low speed or curvature radius < 100 m at low speed), remains active
  // until ego heading vs lead vehicle error is below threshold for 10
  // consecutive frames AND lateral dist to leader reference line < 0.4 m.
  static thread_local bool sharp_turn_active_;
  static thread_local int sharp_turn_recovery_counter_;

  static std::string lead_vehicle_target_lane_id_;

  static std::unordered_map<int, std::string>
      last_lay1_first_step_leading_id_;
  static std::unordered_map<int, double>
      last_lay1_first_step_leading_s_;

  static std::unordered_map<int, bool> first_step_processed_;

  // Thread-local: each worker thread gets its own copy to avoid data races
  static thread_local std::unordered_map<std::string, std::vector<ObstacleInfo>>
      obstacle_groups_;
  static thread_local std::vector<pnc::PathPoint> shifted_path_;
  // Ego's lateral distance (l) on the platoon leader reference line, computed
  // in ClosedLoopSimulate.  Used to infer the leader's turn direction when
  // current_turn_signal() is TURN_NONE.
  static thread_local double ego_platoon_l_;
  // Leader turn / lane-change direction for the current planning cycle,
  // evaluated in ClosedLoopSimulate and retained for a short hold time after
  // the leader's turn signal is switched off.  Read by
  // EgoAgentForwardSimOneStep and ComputeLcObstacleAvoidanceSteerAndAcc.
  static thread_local pnc::TurnSignal lc_turn_dir_;
  // Wall-clock time (s) when lc_turn_dir_ was last refreshed from a valid
  // leader turn signal; used to implement the hold.
  static thread_local double lc_turn_dir_last_seen_time_;
  static std::unordered_map<std::string, bool> obs_is_static_;

  // Lightweight lead-vehicle precomputation step, holding only the fields
  // needed when the precomputed data is used.
  struct LightObstacleInfo {
    SLBoundary sl_boundary;
    pnc::Box2d bounding_box;
    CandidateTrajectoryPoint pt;
    LightObstacleInfo(const SLBoundary& _sl_boundary,
                      const pnc::Box2d& _bounding_box,
                      const CandidateTrajectoryPoint& _pt)
        : sl_boundary(_sl_boundary),
          bounding_box(_bounding_box),
          pt(_pt) {}
  };

  // Lead vehicle precomputation: the platoon leader (V2V) follows its
  // prediction trajectory with uniform acceleration, identical across all
  // futures.  Precompute 30 steps once per planning cycle to avoid redundant
  // simulation in OtherAgentsForwardSimOneStep.
  static bool lead_precomputed_;
  static std::vector<LightObstacleInfo> lead_precomputed_steps_;
  static int lead_precomputed_step_index_;

  // 当前 future 整个动作序列（第 1 层起）仿真结束时的相对时间，在
  // SimulateOneFuture 里计算。追及判定（FindGapVehicles）用它换算“剩余仿真
  // 时间”（= sim_horizon_end_time_ − 当前仿真时刻），避免用单层 during_time
  // 减跨层累计的时间导致后续层剩余时间恒为 0。
  double sim_horizon_end_time_ = 0.0;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_TASKS_DECIDERS_EUDM_FORWARD_SIMULATION_FORWARD_SIMULATION_H_