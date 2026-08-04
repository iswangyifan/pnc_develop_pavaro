/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/multi_candi_traj_optimizer.h"

#include "common/logger/logger.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/math/math_utils.h"
#include "common/util/util.h"
#include "common/frame/frame.h"
#include "common/thread_pool/thread_pool.h"
#include "common/time/time.h"

namespace deepway {
namespace planning {

constexpr double kOnLaneLatBuffer = 0.8;

MultiCandiTrajOptimizer::MultiCandiTrajOptimizer(
    const pnc::TaskConfig& config,
    const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {
  task_config_ = config_.multi_candi_traj_optimizer_config();
}

void MultiCandiTrajOptimizer::Init(const pnc::TaskConfig& config) {
  ADEBUG << "Initializing MultiCandiTrajOptimizer with config: " << config.DebugString();
  config_ = config;
  task_config_ = config_.multi_candi_traj_optimizer_config();
  truck_config_ = pnc::TruckConfigProvider::GetConfig();

  admm_ilqr_solver_.Init(internal_, task_config_);
  evaluator_.Init(task_config_);
}

void MultiCandiTrajOptimizer::Reset() {
  tracked_obstacles_.clear();
  prev_frame_timestamp_ = -1.0;
}

bool MultiCandiTrajOptimizer::Process(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    Frame* const frame) {
  if (!task_config_.enabled()) {
    AERROR << "Skip MultiCandiTrajOptimizer according config.";
    return true;
  }
  
  if (reference_line_info == nullptr || frame == nullptr) {
    return false;
  }

  const double t_start = pnc::Time::WallNowInSeconds();
  double step_start = pnc::Time::WallNowInSeconds();

  Prepare(reference_line_info, frame);
  const double t_prepare_ms = (pnc::Time::WallNowInSeconds() - step_start) * 1000.0;
  step_start = pnc::Time::WallNowInSeconds();

  if (!InitReferenceLineMap(reference_line_info, frame)) {
    AERROR << "Failed to initialize reference line map.";
    return false;
  }
  UpdateObstacleTracking();
  auto lane_tasks = BuildLaneTasks(frame, reference_line_info);
  if (lane_tasks.empty()) {
    AERROR << "No valid reference lines for candidate generation.";
    return false;
  }
  const double t_build_ms = (pnc::Time::WallNowInSeconds() - step_start) * 1000.0;
  step_start = pnc::Time::WallNowInSeconds();

  std::vector<std::vector<State>> all_optimized_states;
  std::vector<std::vector<Control>> all_optimized_controls;
  if (!RunPerLaneTasks(frame, lane_tasks, &all_optimized_states,
                       &all_optimized_controls)) {
    return false;
  }
  const double t_sim_solve_ms = (pnc::Time::WallNowInSeconds() - step_start) * 1000.0;
  step_start = pnc::Time::WallNowInSeconds();

  if (!EvaluateAndOutput(frame, reference_line_info, all_optimized_states,
                         all_optimized_controls)) {
    return false;
  }
  const double t_eval_ms = (pnc::Time::WallNowInSeconds() - step_start) * 1000.0;
  const double t_total_ms = (pnc::Time::WallNowInSeconds() - t_start) * 1000.0;

  ADEBUG << "[MultiCandiOpt] prepare=" << t_prepare_ms
         << "ms  build=" << t_build_ms
         << "ms  sim+solve=" << t_sim_solve_ms
         << "ms  eval=" << t_eval_ms
         << "ms  |  total=" << t_total_ms << "ms";
  return true;
}

std::vector<MultiCandiTrajOptimizer::LaneTaskInfo>
MultiCandiTrajOptimizer::BuildLaneTasks(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  const std::string target_lane_id = reference_line_info->path_id();
  std::vector<LaneTaskInfo> lane_tasks;

  for (const auto& ref_line_info_pair : reference_line_map_) {
    auto ref_line_info_ptr = ref_line_info_pair.second;
    if (ref_line_info_ptr == nullptr) {
      continue;
    }
    // MakeStopDecision(frame, ref_line_info_ptr);
    MakeStopDecisionForRightTurn(frame, ref_line_info_ptr);

    LaneTaskInfo info;
    info.lane_id = ref_line_info_pair.first;
    info.ref_line_info = ref_line_info_ptr;
    info.is_target_lane = (ref_line_info_pair.first == target_lane_id);
    info.idm_desired_speed_override = -1.0;
    if (info.is_target_lane) {
      const auto& lane_change_status =
          internal_->planning_status().lane_change_status();
      if (lane_change_status.status() ==
              LaneChangeStatus::LANE_CHANGE_PREPARE &&
          lane_change_status.prepare_speed() > 0.0) {
        info.idm_desired_speed_override = lane_change_status.prepare_speed();
        ADEBUG << "Use lane change prepare speed for IDM: "
               << info.idm_desired_speed_override;
      }
    }
    lane_tasks.push_back(std::move(info));
  }
  return lane_tasks;
}

bool MultiCandiTrajOptimizer::RunPerLaneTasks(
    Frame* const frame,
    const std::vector<LaneTaskInfo>& lane_tasks,
    std::vector<std::vector<State>>* all_optimized_states,
    std::vector<std::vector<Control>>* all_optimized_controls) {

  std::vector<PerLaneResult> lane_results(lane_tasks.size());
  std::vector<std::future<void>> futures;
  auto pool = deepway::pnc::ThreadPool::Instance();

  for (size_t t = 0; t < lane_tasks.size(); ++t) {
    auto func = [this, t, frame, &lane_tasks, &lane_results]() {
      const auto& task_info = lane_tasks[t];
      auto& result = lane_results[t];

      bool generated = false;
      switch (ResolveInitialTrajSource()) {
        case MultiCandiTrajOptimizerConfig::INIT_SRC_EUDM:
          generated =
              GenerateCandidatesByEudm(task_info, frame, &result.candidates);
          break;
        case MultiCandiTrajOptimizerConfig::INIT_SRC_PATH_SPEED_DATA:
          generated =
              GenerateCandidatesByPathSpeedData(task_info, &result.candidates);
          break;
        default:
          break;
      }
      if (!generated) {
        // 兜底用前馈仿真：自包含，不依赖 EUDM 或上游 path/speed task。
        ADEBUG << "[MultiCandiOpt] fallback to feedforward simulation, lane: "
               << task_info.lane_id;
        GenerateLaneCandidates(task_info, &result.candidates);
      }

      result.optimized_states.resize(result.candidates.size());
      result.optimized_controls.resize(result.candidates.size());
      result.solve_success.resize(result.candidates.size(), 0);

      // double solve_start = pnc::Time::WallNowInSeconds();
      Control u_prev_init;
      u_prev_init << planning_start_point_.a(),
          std::atan(planning_start_point_.path_point().kappa() *
                    truck_config_.tractor_config().wheel_base());
      for (size_t i = 0; i < result.candidates.size(); ++i) {
        AdmmIlqrSolver solver;
        solver.Init(internal_, task_config_);
        bool ret = solver.Solve(
            init_state_, u_prev_init, result.candidates[i].controls,
            result.candidates[i].reference, frame,
            task_info.ref_line_info,
            &result.optimized_states[i], &result.optimized_controls[i]);
        result.solve_success[i] = static_cast<uint8_t>(ret);
      }
      // ADEBUG << "[MultiCandiOpt] lane=" << task_info.lane_id
      //        << " solve=" << (pnc::Time::WallNowInSeconds() - solve_start) *
      //        1000.0 << "ms";
    };
    futures.push_back(pool->submit(func));
  }

  for (auto& future : futures) {
    future.get();
  }

  candidates_.clear();
  all_optimized_states->clear();
  all_optimized_controls->clear();
  for (auto& result : lane_results) {
    for (size_t i = 0; i < result.candidates.size(); ++i) {
      if (!result.solve_success[i]) {
        continue;
      }
      candidates_.push_back(result.candidates[i]);
      all_optimized_states->push_back(std::move(result.optimized_states[i]));
      all_optimized_controls->push_back(std::move(result.optimized_controls[i]));
    }
  }

  ADEBUG << "Generated " << candidates_.size()
         << " candidate trajectories (after solve).";

  if (candidates_.empty()) {
    AERROR << "All candidate trajectory optimizations failed.";
    return false;
  }
  if (candidates_.size() != all_optimized_states->size() ||
      candidates_.size() != all_optimized_controls->size()) {
    AERROR << "Optimized results size mismatch.";
    return false;
  }
  return true;
}

bool MultiCandiTrajOptimizer::EvaluateAndOutput(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::vector<std::vector<State>>& all_optimized_states,
    const std::vector<std::vector<Control>>& all_optimized_controls) {
  const auto& obstacles = frame->obstacles();

  std::vector<EvaluatorCandidate> eval_candidates;
  for (int i = 0; i < static_cast<int>(candidates_.size()); ++i) {
    EvaluatorCandidate eval_cand;
    eval_cand.lane_id = candidates_[i].lane_id;
    eval_cand.label = candidates_[i].label;
    eval_cand.reference = candidates_[i].reference;
    eval_cand.states = all_optimized_states[i];
    eval_cand.controls = all_optimized_controls[i];
    eval_candidates.push_back(eval_cand);
    ADEBUG << "Eval candidate " << i << ", lane_id: " << eval_cand.lane_id
           << ", label: " << eval_cand.label;
  }

  double target_speed = reference_line_info->cruise_speed();
  int best_idx =
      evaluator_.Evaluate(frame, reference_line_info, obstacles,
                          last_best_lane_id_, target_speed, &eval_candidates);

  if (best_idx < 0 || best_idx >= static_cast<int>(candidates_.size())) {
    AERROR << "Evaluator failed to select a valid trajectory. Generating "
              "emergency stop fallback trajectory.";
    if (!GenerateEmergencyStopTrajectory(reference_line_info)) {
      AERROR << "Failed to generate emergency stop trajectory.";
      return false;
    }
    last_best_lane_id_ = reference_line_info->path_id();
    ADEBUG << "Generated emergency stop trajectory, set last_best_lane_id_: "
           << last_best_lane_id_;
  } else {
    size_t target_index = static_cast<size_t>(best_idx);
    if (!GetOptimizedTrajectory(all_optimized_states[target_index],
                                all_optimized_controls[target_index],
                                reference_line_info)) {
      AERROR << "Failed to get optimized trajectory.";
      return false;
    }
    last_best_lane_id_ = candidates_[target_index].lane_id;
    ADEBUG << "last_best_lane_id_: " << last_best_lane_id_;
  }
  return true;
}

void MultiCandiTrajOptimizer::Prepare(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    Frame* const frame) {
  planning_start_point_ = frame->planning_start_point();
  init_state_ << planning_start_point_.path_point().x(),
      planning_start_point_.path_point().y(),
      planning_start_point_.path_point().theta(), planning_start_point_.v();

  pnc::Vec2d truck_xy{init_state_(0), init_state_(1)};
  reference_line_info->reference_line().XYToSL(truck_xy, &truck_sl_);
}

bool MultiCandiTrajOptimizer::SimulateTrajectory(
    std::shared_ptr<ReferenceLineInfo> const ref_line_info,
    bool use_free_road,
    std::vector<State>* ref_traj,
    std::vector<Control>* ref_controls,
    IntelligentDriverModel& idm,
    PurePursuitController& pp,
    BicycleModel& dynamics,
    const ObstacleSLCache& obs_sl_cache) {
  ref_traj->clear();
  ref_controls->clear();
  ref_traj->push_back(init_state_);

  std::vector<pnc::PathPoint> target_path =
      ref_line_info->reference_line().reference_points();
  double init_steer = std::atan(planning_start_point_.path_point().kappa() *
                                truck_config_.tractor_config().wheel_base());

  for (int i = 0; i < task_config_.horizon(); ++i) {
    double desired_acc = 0.0;
    if (use_free_road) {
      desired_acc =
          idm.ComputeFreeRoadAcceleration(ref_traj->back()(3));
    } else {
      ObstacleInfo nearest_obstacle;
      // time_index: i+1 because step 0 is init, step 1 is after first time_step
      if (!GetNearestFrontObstacles(ref_line_info, i + 1, ref_traj->back(),
                                    obs_sl_cache, &nearest_obstacle)) {
        return false;
      }
      double ff_acc = nearest_obstacle.a < 0.0 ? nearest_obstacle.a : 0.0;
      desired_acc =
          idm.ComputeAcceleration(ref_traj->back()(3), nearest_obstacle.v,
                                  nearest_obstacle.s, ff_acc);
    }

    double last_acc = i == 0 ? planning_start_point_.a()
                             : ref_controls->back()(0);
    LimitLongitudinalControl(task_config_.time_step(), last_acc, &desired_acc);

    double steer_angle = 0.0;
    pp.ComputeControlCommand(target_path, ref_traj->back(),
                             &steer_angle);
    double last_steer_angle =
        i == 0 ? init_steer : ref_controls->back()(1);
    LimitLateralControl(task_config_.time_step(), ref_traj->back()(3),
                        last_steer_angle, &steer_angle);

    Control control_vec;
    control_vec << desired_acc, steer_angle;
    ref_controls->push_back(control_vec);
    State next_state = dynamics.Step(ref_traj->back(), control_vec);
    ref_traj->push_back(next_state);
  }

  // Project trajectory points back onto the reference line
  for (size_t i = 0; i < ref_traj->size(); ++i) {
    pnc::PathPoint ref_point =
        ref_line_info->reference_line().GetReferencePoint(
            (*ref_traj)[i](0), (*ref_traj)[i](1));
    State state;
    state << ref_point.x(), ref_point.y(), ref_point.theta(),
        (*ref_traj)[i](3);
    (*ref_traj)[i] = state;
  }

  return true;
}

bool MultiCandiTrajOptimizer::InitReferenceLineMap(
    std::shared_ptr<ReferenceLineInfo> const target_reference_line_info,
    Frame* const frame) {
  reference_line_map_.clear();

  reference_line_map_[target_reference_line_info->path_id()] =
      target_reference_line_info;

  constexpr double front_length_thres = 20.0;
  constexpr double back_length_thres = 3.0;
  constexpr double lateral_offset_thres = 8.0;
  
  pnc::Vec2d truck_xy{init_state_(0), init_state_(1)};
  auto reference_line_infos = frame->GetPrioritizedReferenceLineInfos();
  for (const auto& ref_info : reference_line_infos) {
    if (ref_info == nullptr) {
      continue;
    }
    pnc::SLPoint sl_point;
    if (!ref_info->reference_line().XYToSL(truck_xy, &sl_point)) {
      continue;
    }
    double front_length =
        ref_info->reference_line().reference_points().back().s() - sl_point.s();
    double back_length =
        sl_point.s() -
        ref_info->reference_line().reference_points().front().s();
    if (front_length < front_length_thres || back_length < back_length_thres) {
      continue;
    }
    if (std::abs(sl_point.l()) > lateral_offset_thres) {
      continue;
    }
    reference_line_map_[ref_info->path_id()] = ref_info;
  }

  return !reference_line_map_.empty();
}

void MultiCandiTrajOptimizer::ComputeCurvatureSpeedLimit(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    double* const speed_limit) const {
  constexpr double kMinimalKappa = 1e-4;
  const auto& ref_points =
      reference_line_info->reference_line().reference_points();
  if (ref_points.empty()) {
    return;
  }
  pnc::Vec2d truck_xy{init_state_(0), init_state_(1)};
  pnc::SLPoint truck_sl;
  reference_line_info->reference_line().XYToSL(truck_xy, &truck_sl);
  const double lookahead_dist =
      task_config_.horizon() * task_config_.time_step() * (*speed_limit);
  double max_kappa = 0.0;
  for (const auto& pt : ref_points) {
    const double ds = pt.s() - truck_sl.s();
    if (ds < 0.0 || ds > lookahead_dist) {
      continue;
    }
    max_kappa = std::max(max_kappa, std::fabs(pt.kappa()));
  }
  if (max_kappa <= kMinimalKappa) {
    return;
  }
  const double v_curve =
      std::sqrt(FLAGS_max_centripetal_acceleration / max_kappa);
  // ADEBUG << "Curvature speed limit: max_kappa=" << max_kappa
  //        << ", v_curve=" << v_curve;
  *speed_limit = std::min(*speed_limit, v_curve);
}

MultiCandiTrajOptimizer::LocalControllers
MultiCandiTrajOptimizer::CreateLocalControllers(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    double desired_velocity_override) const {
  LocalControllers controllers;
  double desired_velocity =
    desired_velocity_override > 0.0
      ? desired_velocity_override
      : reference_line_info->cruise_speed();
  desired_velocity = std::min(
    desired_velocity, reference_line_info->reference_line().max_speed_limit());
  ComputeCurvatureSpeedLimit(reference_line_info, &desired_velocity);

  double acc_min = FLAGS_comfortable_longitudinal_acceleration_lower_bound;
  double acc_max = FLAGS_comfortable_longitudinal_acceleration_upper_bound;
  double time_headway = FLAGS_longitudinal_follow_time_gap;
  double safe_distance = FLAGS_longitudinal_safe_distance;

  IDMParameters idm_params{
      desired_velocity,
      time_headway,
      acc_max,
      -acc_min,
      safe_distance,
      task_config_.idm_configs().acceleration_exponent(),
      task_config_.idm_configs().lead_acc_feedforward_gain()};
  controllers.idm.Init(idm_params);

  controllers.pp.Init(
      truck_config_.tractor_config().wheel_base(),
      task_config_.pure_pursuit_configs().lookahead_dist_ratio(),
      task_config_.pure_pursuit_configs().min_lookahead_dist());

  controllers.dynamics.Init(task_config_.time_step(),
                            truck_config_.tractor_config().wheel_base());

  return controllers;
}

ObstacleSLCache MultiCandiTrajOptimizer::PrecomputeObstacleSLCache(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    double start_time, int horizon, double time_step,
    const std::unordered_map<std::string, TrackedObstacleState>&
        tracked_obstacles) {
  ObstacleSLCache cache;
  if (reference_line_info == nullptr) {
    return cache;
  }

  const int total_steps = horizon + 1;  // index 0..horizon

  // Compute ego initial s for pre-filtering
  pnc::Vec2d ego_xy{init_state_(0), init_state_(1)};
  pnc::SLPoint ego_sl;
  reference_line_info->reference_line().XYToSL(ego_xy, &ego_sl);
  const double ego_start_s = ego_sl.s();

  for (const auto* obstacle :
       reference_line_info->path_decision()->obstacles().Items()) {
    if (obstacle == nullptr) {
      continue;
    }

    ObstacleSLEntry entry;
    entry.obs_info.obstacle_ptr = obstacle;
    entry.is_static = obstacle->is_virtual() || obstacle->is_static();
    entry.filtered = false;

    if (entry.is_static) {
      // Static/virtual: store a single SL boundary
      entry.sl_boundaries.push_back(obstacle->sl_boundary());
      // Static obstacles: s is the boundary start, speed and acceleration are zero
      entry.obs_info.s = entry.sl_boundaries[0].start_s();
      entry.obs_info.v = 0.0;
      entry.obs_info.a = 0.0;
      entry.velocities.push_back(0.0);

      // pre-filter — check if always behind ego or always off-lane
      const auto& sl = entry.sl_boundaries[0];
      if (sl.end_s() < ego_start_s) {
        entry.filtered = true;
      } else if (!reference_line_info->reference_line().IsOnLane(
                     sl, kOnLaneLatBuffer)) {
        entry.filtered = true;
      }
    } else {
      // Dynamic: pre-compute SL boundaries for each time step
      entry.sl_boundaries.resize(total_steps);
      entry.velocities.resize(total_steps);
      bool always_behind = true;
      bool always_off_lane = true;

      // Check if this obstacle is being tracked with estimated acceleration
      auto tracked_it = tracked_obstacles.find(obstacle->id());
      const bool is_tracked = (tracked_it != tracked_obstacles.end());

      if (is_tracked && obstacle->HasTrajectory()) {
        // Use kinematic model with estimated acceleration
        const auto& tracked = tracked_it->second;
        const double v0 = tracked.current_speed;
        const double a_est = tracked.estimated_acc;
        const auto trajectory = obstacle->trajectory();
        const auto& traj_points = trajectory.trajectory_point();
        const double s_base =
            traj_points.empty() ? 0.0
                                : traj_points.Get(0).path_point().s();
        // ADEBUG << "Precompute SL cache for tracked obstacle " << obstacle->id()
        //        << ", v0=" << v0 << ", a_est=" << a_est
        //        << ", s_base=" << s_base;

        for (int i = 0; i < total_steps; ++i) {
          double time = start_time + i * time_step;
          double delta_s = v0 * time + 0.5 * a_est * time * time;
          delta_s = std::max(0.0, delta_s);
          double pred_s = s_base + delta_s;
          pnc::Box2d bounding_box = obstacle->GetBoundingBoxAtS(pred_s);

          if (!reference_line_info->reference_line().GetSLBoundary(
                  bounding_box, &entry.sl_boundaries[i])) {
            entry.sl_boundaries[i] = obstacle->sl_boundary();
          }

          if (entry.sl_boundaries[i].end_s() >= ego_start_s) {
            always_behind = false;
          }
          if (reference_line_info->reference_line().IsOnLane(
                  entry.sl_boundaries[i], kOnLaneLatBuffer)) {
            always_off_lane = false;
          }
          // Pre-compute velocity at this time step: v(t) = v0 + a_est * t, clamped >= 0
          entry.velocities[i] = std::max(0.0, v0 + a_est * time);
        }
        // Store tracked kinematic state for IDM feedforward
        entry.obs_info.s = s_base;
        entry.obs_info.v = v0;
        entry.obs_info.a = a_est;
      } else {
        // Default: use prediction trajectory bounding box at time t
        for (int i = 0; i < total_steps; ++i) {
          double t = start_time + i * time_step;
          pnc::Box2d bounding_box = obstacle->GetBoundingBoxAtTime(t);
          if (!reference_line_info->reference_line().GetSLBoundary(
                  bounding_box, &entry.sl_boundaries[i])) {
            entry.sl_boundaries[i] = obstacle->sl_boundary();
          }

          if (entry.sl_boundaries[i].end_s() >= ego_start_s) {
            always_behind = false;
          }
          if (reference_line_info->reference_line().IsOnLane(
                  entry.sl_boundaries[i], kOnLaneLatBuffer)) {
            always_off_lane = false;
          }
          // Untracked: treat velocity as constant (raw obstacle speed)
          entry.velocities[i] = obstacle->speed();
        }
        // Untracked dynamic: use raw obstacle speed/acceleration
        entry.obs_info.s = entry.sl_boundaries[0].start_s();
        entry.obs_info.v = obstacle->speed();
        entry.obs_info.a = obstacle->acceleration();
      }
      entry.filtered = always_behind || always_off_lane;
    }

    cache[obstacle->id()] = std::move(entry);
  }

  return cache;
}

bool MultiCandiTrajOptimizer::GetNearestFrontObstacles(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    int time_index, State ego_state,
    const ObstacleSLCache& obs_sl_cache,
    ObstacleInfo* const nearest_obstacle) {
  nearest_obstacle->obstacle_ptr = nullptr;
  nearest_obstacle->s = std::numeric_limits<double>::max();

  if (reference_line_info == nullptr) {
    return false;
  }

  pnc::Vec2d ego_xy{ego_state(0), ego_state(1)};
  pnc::SLPoint ego_sl;
  reference_line_info->reference_line().XYToSL(ego_xy, &ego_sl);
  double truck_end_s = ego_sl.s() +
                       truck_config_.tractor_config().rear_axle_to_center() +
                       truck_config_.tractor_config().front_edge_to_center();

  double min_distance = std::numeric_limits<double>::max();
  const ObstacleSLEntry* nearest_entry = nullptr;

  for (const auto& pair : obs_sl_cache) {
    const auto& entry = pair.second;
    if (entry.filtered || entry.obs_info.obstacle_ptr == nullptr) {
      continue;
    }

    const SLBoundary& obst_sl_boundary =
        entry.is_static ? entry.sl_boundaries[0]
                        : entry.sl_boundaries[time_index];

    double distance = obst_sl_boundary.start_s() - truck_end_s;
    if (distance < 0) {
      continue;
    }
    if (!reference_line_info->reference_line().IsOnLane(obst_sl_boundary,
                                                       kOnLaneLatBuffer)) {
      continue;
    }
    if (distance < min_distance) {
      min_distance = distance;
      nearest_entry = &entry;
    }
  }

  if (nearest_entry != nullptr) {
    nearest_obstacle->obstacle_ptr = nearest_entry->obs_info.obstacle_ptr;
    nearest_obstacle->s = min_distance;
    // Use pre-computed velocity for the queried time step
    nearest_obstacle->v = nearest_entry->is_static
                              ? nearest_entry->velocities[0]
                              : nearest_entry->velocities[time_index];
    nearest_obstacle->a = nearest_entry->obs_info.a;
  }

  return true;
}

void MultiCandiTrajOptimizer::LimitLongitudinalControl(double dt, double last_acc,
                                                 double* const desired_acc) {
  const double max_acc = FLAGS_comfortable_longitudinal_acceleration_upper_bound;
  const double min_acc = FLAGS_comfortable_longitudinal_acceleration_lower_bound;
  const double max_jerk = FLAGS_longitudinal_jerk_upper_bound;
  const double min_jerk = FLAGS_longitudinal_jerk_lower_bound;

  double desired_jerk = (*desired_acc - last_acc) / dt;
  desired_jerk = pnc::Clamp(desired_jerk, min_jerk, max_jerk);
  *desired_acc = last_acc + desired_jerk * dt;
  *desired_acc = pnc::Clamp(*desired_acc, min_acc, max_acc);
}

void MultiCandiTrajOptimizer::LimitLateralControl(double dt, double velocity,
                                            double last_steer_angle,
                                            double* const steer_angle) {
  const double max_lateral_acc = FLAGS_lateral_acceleration_bound;
  const double min_lateral_acc = -FLAGS_lateral_acceleration_bound;
  const double max_lateral_jerk = FLAGS_lateral_jerk_bound;
  const double min_lateral_jerk = -FLAGS_lateral_jerk_bound;

  const auto truck_param =
      pnc::TruckConfigProvider::GetConfig().tractor_config();
  const double steer_angle_limit =
      truck_param.max_steer_angle() / truck_param.steer_ratio() / 180.0 * M_PI;
  const double steer_angle_rate_limit = truck_param.max_steer_angle_rate() /
                                        truck_param.steer_ratio() / 180.0 *
                                        M_PI;
  double wheel_base = truck_config_.tractor_config().wheel_base();
  double desired_lat_acc =
      std::pow(velocity, 2) * std::tan(*steer_angle) / wheel_base;
  double last_lat_acc =
      std::pow(velocity, 2) * std::tan(last_steer_angle) / wheel_base;
  double desired_lat_jerk = (desired_lat_acc - last_lat_acc) / dt;
  desired_lat_jerk =
      pnc::Clamp(desired_lat_jerk, min_lateral_jerk, max_lateral_jerk);
  desired_lat_acc = last_lat_acc + desired_lat_jerk * dt;
  desired_lat_acc =
      pnc::Clamp(desired_lat_acc, min_lateral_acc, max_lateral_acc);
  *steer_angle = std::atan(desired_lat_acc * wheel_base /
                           (std::max(velocity * velocity, 1e-2)));

  double steer_angle_rate =
      pnc::NormalizeAngle(*steer_angle - last_steer_angle) / dt;
  steer_angle_rate = pnc::Clamp(steer_angle_rate, -steer_angle_rate_limit,
                                steer_angle_rate_limit);
  *steer_angle = pnc::NormalizeAngle(last_steer_angle + steer_angle_rate * dt);
  *steer_angle =
      pnc::Clamp(*steer_angle, -steer_angle_limit, steer_angle_limit);
}

bool MultiCandiTrajOptimizer::GetOptimizedTrajectory(
    const std::vector<State>& optimized_state,
    const std::vector<Control>& optimized_control,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {

  if (optimized_state.size() != optimized_control.size() + 1) {
    AERROR << "Optimized state size is not equal to control size + 1.";
    return false;
  }
  
  PathData* path_data = reference_line_info->mutable_path_data();
  SpeedData* speed_data = reference_line_info->mutable_speed_data();

  // 1. set path data
  path_data->set_start_point(planning_start_point_.path_point());
  path_data->set_label("regular");
  std::vector<pnc::PathPoint> planned_path;
  for (int i = 0; i < optimized_state.size(); ++i) {
    pnc::PathPoint path_point;
    path_point.set_x(optimized_state[i](0));
    path_point.set_y(optimized_state[i](1));
    path_point.set_theta(optimized_state[i](2));
    if (i == 0) {
      double kappa = planning_start_point_.path_point().kappa();
      path_point.set_kappa(kappa);
      path_point.set_s(0.0);
      // 起点 dkappa 取自规划起点。不设的话 UpdatePlannedPath 会回头去查
      // PATH_OPTIMIZER 填的 reference_points_，MCTO 不该依赖那个 task。
      path_point.set_dkappa(planning_start_point_.path_point().dkappa());
    } else if (i == optimized_state.size() - 1) {
      double s = planned_path.back().s() +
                 std::hypot(optimized_state[i](0) - optimized_state[i - 1](0),
                            optimized_state[i](1) - optimized_state[i - 1](1));
      path_point.set_s(s);
      double kappa = planned_path.back().kappa();
      path_point.set_kappa(kappa);
    } else {
      double s = planned_path.back().s() + 
                 std::hypot(optimized_state[i](0) - optimized_state[i - 1](0),
                            optimized_state[i](1) - optimized_state[i - 1](1));
      path_point.set_s(s);
      double kappa = std::tan(optimized_control[i](1)) /
                     truck_config_.tractor_config().wheel_base();
      path_point.set_kappa(kappa);
    }
    if (i % 5 == 0) {
      ADEBUG << "Planned Path Point: " << i << ", s=" << path_point.s()
             << ": x=" << path_point.x() << ", y=" << path_point.y()
             << ", theta=" << path_point.theta()
             << ", kappa=" << path_point.kappa();
    }
    planned_path.emplace_back(path_point);
  }
  path_data->set_planned_path(planned_path);
  path_data->UpdatePlannedPath();

  // 2. set speed data
  speed_data->clear();
  for (int i = 0; i < optimized_state.size(); ++i) {
    double t = i * task_config_.time_step();
    double s = path_data->planned_path()[i].s();
    double v = optimized_state[i](3);
    double a = 0.0;
    double da = 0.0;
    if (i == 0) {
      a = optimized_control[i](0);
      da = 0.0;
    } else if (i == optimized_state.size() - 1) {
      a = speed_data->back().a();
      da = speed_data->back().da();
    } else {
      a = optimized_control[i](0);
      da = (a - optimized_control[i - 1](0)) / task_config_.time_step();
    }
    speed_data->AppendSpeedPoint(t, s, v, a, da);
    if (i % 5 == 0) {
      ADEBUG << "Planned Speed Point: " << i << ", t=" << t << ", s=" << s
             << ", v=" << v << ", a=" << a << ", da=" << da;
    }
  }

  // 3. Check for negative speeds and truncate trajectory if needed
  const int total_pts = static_cast<int>(speed_data->size());
  int truncate_idx = -1;
  for (int i = 1; i < total_pts; ++i) {
    const double v = (*speed_data)[i].v();
    if (v < -0.05) {
      truncate_idx = i;
      ADEBUG << "Trajectory issue at index " << truncate_idx << ": v=" << v
             << ". Freezing tail.";
      break;
    }
  }
  if (truncate_idx > 0 && truncate_idx < total_pts) {
    // Save the first truncate_idx valid points
    std::vector<pnc::SpeedPoint> valid_pts(speed_data->begin(),
                                           speed_data->begin() + truncate_idx);
    const double frozen_s = valid_pts.back().s();
    const double dt = task_config_.time_step();

    // Rebuild speed_data: valid segment + frozen segment
    speed_data->clear();
    for (const auto& sp : valid_pts) {
      speed_data->AppendSpeedPoint(sp.t(), sp.s(), sp.v(), sp.a(), sp.da());
    }
    for (int i = truncate_idx; i < total_pts; ++i) {
      speed_data->AppendSpeedPoint(i * dt, frozen_s, 0.0, 0.0, 0.0);
    }

    // Freeze planned_path in sync: copy the last valid point to all points from truncate_idx onward
    std::vector<pnc::PathPoint> fixed_path = path_data->planned_path();
    if (truncate_idx - 1 < static_cast<int>(fixed_path.size())) {
      const pnc::PathPoint frozen_pt = fixed_path[truncate_idx - 1];
      for (int i = truncate_idx; i < static_cast<int>(fixed_path.size()); ++i) {
        fixed_path[i] = frozen_pt;
      }
      path_data->set_planned_path(fixed_path);
      path_data->UpdatePlannedPath();
    }
  }

  ADEBUG << "Final trajectory: " << path_data->planned_path().size()
         << " points, " << speed_data->size() << " speed points.";
  // for (int i = 0; i < path_data->planned_path().size(); i += 5) {
  //   const auto& pt = path_data->planned_path()[i];
  //   ADEBUG << "Path Point " << i << ": s=" << pt.s() << ", x=" << pt.x()
  //          << ", y=" << pt.y() << ", theta=" << pt.theta()
  //          << ", kappa=" << pt.kappa();
  // }
  // for (int i = 0; i < speed_data->size(); i += 5) {
  //   const auto& sp = (*speed_data)[i];
  //   ADEBUG << "Speed Point " << i << ": t=" << sp.t() << ", s=" << sp.s()
  //          << ", v=" << sp.v() << ", a=" << sp.a() << ", da=" << sp.da();
  // }

  return true;
}

bool MultiCandiTrajOptimizer::GenerateEmergencyStopTrajectory(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  if (reference_line_info == nullptr) {
    AERROR << "reference_line_info is nullptr";
    return false;
  }

  constexpr double kEmergencyStopDuration = 8.0;  // 8 seconds
  const double dt = task_config_.time_step();
  const int horizon = static_cast<int>(kEmergencyStopDuration / dt);
  
  // Emergency deceleration (use comfortable lower bound as emergency deceleration)
  const double emergency_decel = 
      std::abs(FLAGS_comfortable_longitudinal_acceleration_lower_bound / 2);
  
  std::vector<State> emergency_states;
  std::vector<Control> emergency_controls;
  emergency_states.reserve(horizon + 1);
  emergency_controls.reserve(horizon);
  
  emergency_states.push_back(init_state_);
  
  std::vector<pnc::PathPoint> target_path =
      reference_line_info->reference_line().reference_points();

  LocalControllers controllers = CreateLocalControllers(reference_line_info);

  double init_steer = std::atan(planning_start_point_.path_point().kappa() *
                                truck_config_.tractor_config().wheel_base());
  double last_steer = init_steer;
  double last_acc = planning_start_point_.a();
  
  for (int i = 0; i < horizon; ++i) {
    const State& current_state = emergency_states.back();
    double current_v = current_state(3);
    
    // Calculate emergency braking acceleration
    double desired_acc = -emergency_decel;
    
    // If velocity is very small, stop and keep zero velocity
    if (current_v < 0.1) {
      desired_acc = 0.0;
      current_v = 0.0;
    }
    
    // Limit acceleration change rate
    LimitLongitudinalControl(dt, last_acc, &desired_acc);
    
    // Use pure pursuit to follow reference line
    double steer_angle = 0.0;
    controllers.pp.ComputeControlCommand(target_path, current_state,
                                        &steer_angle);
    LimitLateralControl(dt, current_v, last_steer, &steer_angle);
    
    // Create control vector
    Control control_vec;
    control_vec << desired_acc, steer_angle;
    emergency_controls.push_back(control_vec);
    
    // Forward simulate dynamics
    State next_state = controllers.dynamics.Step(current_state, control_vec);

    // Ensure velocity is non-negative
    if (next_state(3) < 0.0) {
      next_state(3) = 0.0;
    }
    
    // Project back to reference line
    // pnc::PathPoint ref_point =
    //     reference_line_info->reference_line().GetReferencePoint(
    //         next_state(0), next_state(1));
    // State projected_state;
    // projected_state << ref_point.x(), ref_point.y(), ref_point.theta(),
    //     next_state(3);
    
    emergency_states.push_back(next_state);
    
    last_acc = desired_acc;
    last_steer = steer_angle;
    
    // If stopped, maintain stopped state for remaining time
    if (current_v < 0.01 && i < horizon - 1) {
      // Fill remaining states with stopped vehicle
      for (int j = i + 1; j < horizon; ++j) {
        Control stop_control;
        stop_control << 0.0, last_steer;
        emergency_controls.push_back(stop_control);
        emergency_states.push_back(next_state);
      }
      break;
    }
  }
  
  AINFO << "Generated emergency stop trajectory with " << emergency_states.size()
        << " states, initial velocity: " << init_state_(3) 
        << " m/s, final velocity: " << emergency_states.back()(3) << " m/s";

  // Convert to trajectory and set in reference_line_info
  return GetOptimizedTrajectory(emergency_states, emergency_controls,
                                reference_line_info);
}

void MultiCandiTrajOptimizer::MakeStopDecision(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  if (reference_line_info == nullptr) {
    return;
  }
  if (reference_line_info->reference_line().reference_points().empty()) {
    return;
  }
  double remain_s =
      reference_line_info->reference_line().reference_points().back().s() -
      reference_line_info->tractor_sl_boundary().end_s();
  // ADEBUG << "tractor end s: " <<
  // reference_line_info->tractor_sl_boundary().end_s();
  constexpr double stop_decision_s_thres = 120.0;
  if (remain_s > stop_decision_s_thres) {
    return;
  }
  const double ref_line_end_stop_s = std::max(
      0.0, reference_line_info->reference_line().reference_points().back().s() -
               truck_config_.tractor_config().wheel_base() -
               truck_config_.tractor_config().front_overhang_length());
  // ADEBUG << "remain_s: " << remain_s << ", ref_line_end_stop_s: " <<
  // ref_line_end_stop_s;
  const std::string stop_wall_id = "8200000" + reference_line_info->path_id();
  planning::util::BuildStopDecision(stop_wall_id, ref_line_end_stop_s, 0.0,
                                    frame, reference_line_info);
}

void MultiCandiTrajOptimizer::MakeStopDecisionForRightTurn(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  if (reference_line_info == nullptr) {
    return;
  }

  if (!reference_line_info->reference_line().is_right_turn_lane()) {
    return;
  }
  Obstacle* nearest_obstacle_ptr = nullptr;
  double min_distance = std::numeric_limits<double>::max();
  for (const auto* obstacle :
       reference_line_info->path_decision()->obstacles().Items()) {
    if (obstacle == nullptr) {
      continue;
    }
    if (obstacle->is_virtual()) {
      continue;
    }
    if (obstacle->perception_obstacle().type() !=
            pnc::PerceptionObstacle::PEDESTRIAN &&
        obstacle->perception_obstacle().type() !=
            pnc::PerceptionObstacle::BICYCLE) {
      continue;
    }
    // ADEBUG << "Checking obstacle " << obstacle->id()
    //        << " for stop decision: type="
    //        << obstacle->perception_obstacle().type()
    //        << ", speed=" << obstacle->speed() << ", position=("
    //        << obstacle->perception_obstacle().position().x() << ", "
    //        << obstacle->perception_obstacle().position().y() << ")";

    auto& obst_sl_boundary = obstacle->sl_boundary();
    if (obst_sl_boundary.end_s() <
        reference_line_info->tractor_sl_boundary().start_s()) {
      continue;
    }
    if ((obstacle->is_static() &&
         reference_line_info->reference_line().IsOnLane(obst_sl_boundary)) ||
        IsJaywalkingPedestrian(obstacle, reference_line_info)) {
      double obst_distance = obst_sl_boundary.start_s() -
                             reference_line_info->tractor_sl_boundary().end_s();
      if (obst_distance < min_distance) {
        min_distance = obst_distance;
        nearest_obstacle_ptr = const_cast<Obstacle*>(obstacle);
      }
    }
  }
  ADEBUG << "Nearest jaywalking pedestrian: "
         << (nearest_obstacle_ptr ? nearest_obstacle_ptr->id() : "None")
         << ", distance s: " <<  (nearest_obstacle_ptr ? min_distance : 0.0);
  if (nearest_obstacle_ptr != nullptr && min_distance < 20.0) {
    ADEBUG << "Adding stop decision for jaywalking pedestrian: "
           << nearest_obstacle_ptr->id()
           << ", start_s: " << nearest_obstacle_ptr->sl_boundary().start_s();
    std::string stop_wall_id = "right_turn_yield_" + nearest_obstacle_ptr->id();
    planning::util::BuildStopDecision(
        stop_wall_id,
        nearest_obstacle_ptr->sl_boundary().start_s(), 5.0, frame,
        reference_line_info);
  }
}

bool MultiCandiTrajOptimizer::IsJaywalkingPedestrian(
    const Obstacle* obst_ptr,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  if (!obst_ptr || !reference_line_info) {
    return false;
  }
  constexpr double regular_speed_threshold = 0.3;
  if (obst_ptr->perception_obstacle().type() ==
      pnc::PerceptionObstacle::PEDESTRIAN || obst_ptr->perception_obstacle().type() ==
      pnc::PerceptionObstacle::BICYCLE) {
    auto ref_point =
        reference_line_info->reference_line().GetReferencePoint(
            obst_ptr->perception_obstacle().position().x(),
            obst_ptr->perception_obstacle().position().y());
    pnc::Vec2d obst_velocity_vec(
        obst_ptr->perception_obstacle().velocity().x(),
        obst_ptr->perception_obstacle().velocity().y());
    pnc::Vec2d ref_line_direction =
        pnc::Vec2d::CreateUnitVec2d(ref_point.theta());
    // ADEBUG << "obst heading: " << obst_ptr->perception_obstacle().heading()
    //        << ", ref_point.theta(): " << ref_point.theta()
    //        << ", v_x: " << obst_ptr->perception_obstacle().velocity().x()
    //        << ", v_y: " << obst_ptr->perception_obstacle().velocity().y();
    ref_line_direction.Normalize();
    double velocity_regular = ref_line_direction.CrossProd(obst_velocity_vec);

    // 获取障碍物在参考线坐标系下的横向偏移 l：
    //   l > 0 表示障碍物在车道中心线左侧，l < 0 表示右侧。
    // velocity_regular（叉积）正值表示速度分量指向左侧，负值指向右侧。
    // 若 l 与 velocity_regular 同号，说明障碍物正在远离车道中心线，
    // 不认为是横穿行人，避免过于保守的停车决策。
    pnc::Vec2d obst_xy(obst_ptr->perception_obstacle().position().x(),
                       obst_ptr->perception_obstacle().position().y());
    pnc::SLPoint obst_sl;
    reference_line_info->reference_line().XYToSL(obst_xy, &obst_sl);
    ADEBUG << "pedestrian's speed: " << obst_ptr->speed()
           << ", regular speed: " << velocity_regular
           << ", l=" << obst_sl.l() << ", id: " << obst_ptr->id();
    if (std::fabs(velocity_regular) > regular_speed_threshold && obst_sl.l() * velocity_regular < 0.0) {
      ADEBUG << "encounter a jaywalking pedestrian";
      return true;
    }
  }
  return false;
}

void MultiCandiTrajOptimizer::GenerateLaneCandidates(
    const LaneTaskInfo& task_info,
    std::vector<CandidateTrajectory>* candidates) {
  LocalControllers controllers = CreateLocalControllers(
      task_info.ref_line_info, task_info.idm_desired_speed_override);

  ObstacleSLCache obs_sl_cache = PrecomputeObstacleSLCache(
      task_info.ref_line_info, planning_start_point_.relative_time(),
      task_config_.horizon(), task_config_.time_step(),
      tracked_obstacles_);

  if (task_info.is_target_lane) {
    constexpr double kObstacleDistThreshold = 300.0;
    ObstacleInfo init_obstacle;
    bool has_front_obstacle = false;
    if (GetNearestFrontObstacles(task_info.ref_line_info, 0,
                                 init_state_, obs_sl_cache,
                                 &init_obstacle)) {
      has_front_obstacle = (init_obstacle.obstacle_ptr != nullptr &&
                            init_obstacle.s < kObstacleDistThreshold);
    }
    ADEBUG << "Target lane: " << task_info.lane_id
           << ", has_front_obstacle: " << has_front_obstacle
           << ", obstacle_id: "
           << (init_obstacle.obstacle_ptr != nullptr
                   ? init_obstacle.obstacle_ptr->id()
                   : "none")
           << ", obstacle_s: " << init_obstacle.s;

    std::vector<State> ref_traj;
    std::vector<Control> ref_controls;
    if (SimulateTrajectory(task_info.ref_line_info, false, &ref_traj,
                           &ref_controls, controllers.idm,
                           controllers.pp, controllers.dynamics,
                           obs_sl_cache)) {
      const std::string label = has_front_obstacle ? "follow" : "cruise";
      candidates->emplace_back(task_info.lane_id, std::move(ref_controls),
                               std::move(ref_traj), label);
      ADEBUG << "Generated " << label << " candidate for target lane: "
             << task_info.lane_id;
    }
  } else {
    std::vector<State> ref_traj;
    std::vector<Control> ref_controls;
    if (SimulateTrajectory(task_info.ref_line_info, false, &ref_traj,
                           &ref_controls, controllers.idm,
                           controllers.pp, controllers.dynamics,
                           obs_sl_cache)) {
      candidates->emplace_back(task_info.lane_id, std::move(ref_controls),
                               std::move(ref_traj), "cruise");
    }
  }
}

bool MultiCandiTrajOptimizer::GenerateCandidatesByPathSpeedData(
    const LaneTaskInfo& task_info,
    std::vector<CandidateTrajectory>* candidates) {
  auto ref_line_info = task_info.ref_line_info;
  if (ref_line_info == nullptr) {
    return false;
  }

  // ref_traj source: true -> B (Pure Pursuit reference-line tracking),
  //                   false -> A (path_data+speed_data combined traj points).
  constexpr bool kUseRefLineTrackingAsRefTraj = false;
  ADEBUG << "GenerateCandidatesByPathSpeedData ref_traj source: "
         << (kUseRefLineTrackingAsRefTraj
                 ? "B (Pure Pursuit reference-line tracking)"
                 : "A (path_data+speed_data combined traj points)")
         << ", lane: " << task_info.lane_id;

  // Aggregate path and speed profile into a single trajectory.
  DiscretizedTrajectory trajectory;
  if (!ref_line_info->CombinePathAndSpeedProfile(&trajectory)) {
    AERROR << "Fail to aggregate planning trajectory.";
    return false;
  }

  std::vector<State> ref_traj;
  std::vector<Control> ref_controls;

  double relative_time = ref_line_info->planning_start_point().relative_time();
  ADEBUG << "planning_start_point, relative time: " << relative_time
         << ", x: " << planning_start_point_.path_point().x()
         << ", y: " << planning_start_point_.path_point().y()
         << ", theta: " << planning_start_point_.path_point().theta()
         << ", kappa: " << planning_start_point_.path_point().kappa()
         << ", s: " << planning_start_point_.path_point().s()
         << ", v: " << planning_start_point_.v()
         << ", a: " << planning_start_point_.a()
         << ", da: " << planning_start_point_.da();
  int horizon = task_config_.horizon();
  int step = 0;
  ADEBUG << "trajectory total time: " << trajectory.back().relative_time()
         << ", total s: " << trajectory.back().path_point().s();
  for (double time = relative_time;
       time < trajectory.back().relative_time() + 1e-3;
       time += task_config_.time_step()) {
    pnc::TrajectoryPoint traj_point = trajectory.Evaluate(time);
    State state;
    Control control;
    state << traj_point.path_point().x(), traj_point.path_point().y(),
        traj_point.path_point().theta(), traj_point.v();
    
    double steer_angle = std::atan(traj_point.path_point().kappa() *
                                   truck_config_.tractor_config().wheel_base());
    control << traj_point.a(), steer_angle;
    if (step < horizon) {
      ref_traj.push_back(state);
      ref_controls.push_back(control);
    } else if (step == horizon) {
      // horizon+1-th state (no matching control), to get horizon+1 states.
      ref_traj.push_back(state);
    } else {
      break;
    }
    step++;
  }

  if (ref_traj.empty() || ref_controls.empty()) {
    AERROR << "Empty path-speed reference trajectory.";
    return false;
  }

  // The combined path+speed trajectory can be shorter than the horizon (the
  // upstream path is consumed in < horizon*time_step seconds at high speed).
  // Pad the controls out to the full horizon with constant-velocity (a=0)
  // controls so the candidate holds the last speed instead of being discarded
  // and falling back to the cruise-capped IDM simulation.
  if (static_cast<int>(ref_controls.size()) < horizon) {
    ADEBUG << "path-speed reference shorter than horizon (controls="
           << ref_controls.size() << ", horizon=" << horizon
           << "), padding tail with constant-velocity controls.";
    while (static_cast<int>(ref_controls.size()) < horizon) {
      ref_controls.emplace_back(Control::Zero());
    }
  }

  // B: rebuild ref_traj via Pure Pursuit forward simulation, starting at the
  // path_data initial point and converging onto the reference line. ref_controls
  // is left untouched as the iLQR warm-start.
  if (kUseRefLineTrackingAsRefTraj) {
    LocalControllers controllers = CreateLocalControllers(ref_line_info, -1.0);
    // Shorter-than-default lookahead pulls the reference onto the ref line more
    // aggressively per step.
    constexpr double kLookaheadScale = 0.8;
    controllers.pp.Init(
        truck_config_.tractor_config().wheel_base(),
        task_config_.pure_pursuit_configs().lookahead_dist_ratio() *
            kLookaheadScale,
        task_config_.pure_pursuit_configs().min_lookahead_dist() *
            kLookaheadScale);

    const std::vector<pnc::PathPoint> target_path =
        ref_line_info->reference_line().reference_points();

    // Once the ego passes the end of the (short) reference line, Pure Pursuit
    // has no point ahead and would curl the trajectory back, fabricating a sharp
    // turn. Detect that crossing geometrically and beyond it freeze the heading
    // (steer = 0) to extrapolate straight along the end heading.
    const pnc::PathPoint& ref_end = target_path.back();
    const double end_dir_x = std::cos(ref_end.theta());
    const double end_dir_y = std::sin(ref_end.theta());

    std::vector<State> projected_traj;
    projected_traj.reserve(ref_traj.size());
    State current = ref_traj[0];
    projected_traj.push_back(current);

    for (size_t k = 0; k < ref_controls.size(); ++k) {
      // Signed distance of the ego beyond the reference line end (>= 0: passed).
      const double s_past_end = (current(0) - ref_end.x()) * end_dir_x +
                                (current(1) - ref_end.y()) * end_dir_y;

      double steer_angle = 0.0;
      if (s_past_end < 0.0) {
        controllers.pp.ComputeControlCommand(target_path, current,
                                             &steer_angle);
      }  // else: past the end, freeze heading (steer = 0).

      Control u;
      u << ref_controls[k](0), steer_angle;
      State next = controllers.dynamics.Step(current, u);
      if (next(3) < 0.0) {
        next(3) = 0.0;
      }
      projected_traj.push_back(next);
      current = next;
    }
    ref_traj.swap(projected_traj);
  } else {
    // A: keep the sampled path-speed traj points as ref_traj, extrapolating any
    // missing tail from the last state with the padded (a=0, steer=0) controls.
    LocalControllers controllers = CreateLocalControllers(ref_line_info, -1.0);
    while (static_cast<int>(ref_traj.size()) < horizon + 1) {
      const size_t k = ref_traj.size() - 1;
      State next = controllers.dynamics.Step(ref_traj.back(), ref_controls[k]);
      if (next(3) < 0.0) {
        next(3) = 0.0;
      }
      ref_traj.push_back(next);
    }
  }

  if (ref_traj.size() != ref_controls.size() + 1 ||
      ref_traj.size() != horizon + 1) {
    AERROR << "Reference trajectory size mismatch: states=" << ref_traj.size()
           << ", controls=" << ref_controls.size();
    return false;
  }

  const std::string label = "path_speed";
  candidates->emplace_back(task_info.lane_id, std::move(ref_controls),
                           std::move(ref_traj), label);
  ADEBUG << "Generated " << label
         << " candidate for target lane: " << task_info.lane_id
         << " using path-speed data";
  return true;
}

bool MultiCandiTrajOptimizer::InterpolateEudmState(
    const google::protobuf::RepeatedPtrField<CandidateTrajectoryPoint>& traj,
    const double t, State* const out) const {
  const int n = traj.size();
  if (n == 0 || out == nullptr) {
    return false;
  }
  if (t > traj.Get(n - 1).relative_time() + pnc::kMathEpsilon) {
    return false;
  }
  if (t <= traj.Get(0).relative_time()) {
    const auto& p = traj.Get(0);
    *out << p.path_point().x(), p.path_point().y(), p.path_point().theta(),
        p.v();
    return true;
  }

  int hi = 1;
  while (hi < n - 1 && traj.Get(hi).relative_time() < t) {
    ++hi;
  }
  const auto& p0 = traj.Get(hi - 1);
  const auto& p1 = traj.Get(hi);
  const double span = p1.relative_time() - p0.relative_time();
  const double alpha =
      span > pnc::kMathEpsilon
          ? pnc::Clamp((t - p0.relative_time()) / span, 0.0, 1.0)
          : 0.0;
  // 航向按最短弧插值，避免 ±pi 处跳变。
  *out << p0.path_point().x() +
             alpha * (p1.path_point().x() - p0.path_point().x()),
      p0.path_point().y() + alpha * (p1.path_point().y() - p0.path_point().y()),
      pnc::NormalizeAngle(p0.path_point().theta() +
                          alpha * pnc::NormalizeAngle(
                                      p1.path_point().theta() -
                                      p0.path_point().theta())),
      p0.v() + alpha * (p1.v() - p0.v());
  return true;
}

void MultiCandiTrajOptimizer::SampleEudmControl(
    const google::protobuf::RepeatedPtrField<CandidateTrajectoryPoint>& traj,
    const double t_mid, Control* const out) const {
  const int n = traj.size();
  int idx = 1;
  while (idx < n - 1 &&
         traj.Get(idx).relative_time() < t_mid - pnc::kMathEpsilon) {
    ++idx;
  }
  *out << traj.Get(idx).a(), traj.Get(idx).delta();
}

std::string MultiCandiTrajOptimizer::ActionSequenceSignature(
    const ActionSequence& seq) {
  std::string sig;
  sig.reserve(seq.dcp_actions_size() * 6);
  for (const auto& act : seq.dcp_actions()) {
    sig += std::to_string(static_cast<int>(act.lat_action()));
    sig += ':';
    sig += std::to_string(static_cast<int>(act.lon_action()));
    sig += '|';
  }
  return sig;
}

MultiCandiTrajOptimizerConfig::InitialTrajSource
MultiCandiTrajOptimizer::ResolveInitialTrajSource() const {
  if (task_config_.has_initial_traj_source()) {
    return task_config_.initial_traj_source();
  }
  return task_config_.calculate_initial_traj_by_path_speed_data()
             ? MultiCandiTrajOptimizerConfig::INIT_SRC_PATH_SPEED_DATA
             : MultiCandiTrajOptimizerConfig::INIT_SRC_IDM_SIMULATION;
}

bool MultiCandiTrajOptimizer::ResampleEudmTrajectory(
    const google::protobuf::RepeatedPtrField<CandidateTrajectoryPoint>&
        ego_trajectory,
    std::vector<State>* const ref_traj,
    std::vector<Control>* const ref_controls) const {
  const int horizon = task_config_.horizon();
  const double dt = task_config_.time_step();
  if (horizon <= 0 || dt < pnc::kMathEpsilon || ego_trajectory.size() < 2) {
    return false;
  }

  const double t0 = ego_trajectory.Get(0).relative_time();
  const double covered =
      ego_trajectory.Get(ego_trajectory.size() - 1).relative_time() - t0;
  const double required = horizon * dt;
  // EUDM 与 MCTO 的时域应当配平；覆盖不足过多时放弃，避免用大段直线外推喂 iLQR。
  constexpr double kMinCoverageRatio = 0.8;
  if (covered < required * kMinCoverageRatio) {
    AWARN << "[MultiCandiOpt] EUDM trajectory too short: covered=" << covered
          << "s, required=" << required << "s";
    return false;
  }

  ref_traj->clear();
  ref_controls->clear();
  ref_traj->reserve(horizon + 1);
  ref_controls->reserve(horizon);

  for (int k = 0; k <= horizon; ++k) {
    State state;
    if (!InterpolateEudmState(ego_trajectory, t0 + k * dt, &state)) {
      break;
    }
    ref_traj->push_back(state);
    if (k > 0) {
      // ref_controls[k-1] 作用于 [t_{k-1}, t_k]，取该区间中点处的控制。
      Control control;
      SampleEudmControl(ego_trajectory, t0 + (k - 0.5) * dt, &control);
      ref_controls->push_back(control);
    }
  }

  if (ref_traj->empty()) {
    return false;
  }

  // 末端补齐：按匀速直线外推，保证尺寸契约 states == controls + 1 == horizon + 1。
  BicycleModel dynamics;
  dynamics.Init(dt, truck_config_.tractor_config().wheel_base());
  while (static_cast<int>(ref_controls->size()) < horizon) {
    ref_controls->push_back(Control::Zero());
  }
  while (static_cast<int>(ref_traj->size()) < horizon + 1) {
    const size_t k = ref_traj->size() - 1;
    ref_traj->push_back(dynamics.Step(ref_traj->back(), (*ref_controls)[k]));
  }

  return static_cast<int>(ref_traj->size()) == horizon + 1 &&
         static_cast<int>(ref_controls->size()) == horizon;
}

bool MultiCandiTrajOptimizer::GenerateCandidatesByEudm(
    const LaneTaskInfo& task_info, Frame* const frame,
    std::vector<CandidateTrajectory>* const candidates) {
  if (frame == nullptr || candidates == nullptr) {
    return false;
  }
  const EudmData* const eudm_data = frame->eudm_data();
  if (eudm_data == nullptr || eudm_data->opt_future_size() == 0) {
    ADEBUG << "[MultiCandiOpt] no EUDM opt_future available.";
    return false;
  }

  // EUDM 与 MCTO 共用 frame->planning_start_point()，起点应当一致；偏差过大说明
  // 拿到的不是本帧的 EUDM 输出。
  constexpr double kMaxStartDeviation = 2.0;
  constexpr int kMaxCandidatesPerLane = 3;

  const size_t size_before = candidates->size();
  std::unordered_set<std::string> accepted_signatures;

  for (int i = 0; i < eudm_data->opt_future_size(); ++i) {
    if (static_cast<int>(candidates->size() - size_before) >=
        kMaxCandidatesPerLane) {
      break;
    }
    const Future& future = eudm_data->opt_future(i);
    if (!std::isfinite(future.cost()) || future.realized_scenarios_size() == 0) {
      continue;
    }

    // EUDM 的 target_lane_id 与 reference_line_map_ 的 key 同源(reference_line
    // 的 id)。PLATOON_FOLLOWING 找不到队长参考线时会留空，兜底到自车道。
    std::string lane_id = future.action_sequence().target_lane_id();
    if (lane_id.empty()) {
      lane_id = frame->ego_lane_id();
    }
    if (lane_id != task_info.lane_id) {
      continue;
    }

    // 动作序列相同的 future 会解出同一条轨迹，只留一条，省掉重复的 iLQR。
    if (!accepted_signatures
             .insert(ActionSequenceSignature(future.action_sequence()))
             .second) {
      continue;
    }

    const auto& ego_trajectory = future.realized_scenarios(0).ego_trajectory();
    if (ego_trajectory.size() < 2) {
      continue;
    }
    const double start_deviation =
        std::hypot(ego_trajectory.Get(0).path_point().x() - init_state_(0),
                   ego_trajectory.Get(0).path_point().y() - init_state_(1));
    if (start_deviation > kMaxStartDeviation) {
      AWARN << "[MultiCandiOpt] EUDM future " << i
            << " start deviates from planning start point by "
            << start_deviation << "m, skipped.";
      continue;
    }

    std::vector<State> ref_traj;
    std::vector<Control> ref_controls;
    if (!ResampleEudmTrajectory(ego_trajectory, &ref_traj, &ref_controls)) {
      continue;
    }

    const auto& seq = future.action_sequence();
    const std::string label =
        "eudm#" + std::to_string(i) + "_" +
        EudmLatAction_Name(seq.main_lat_action()) + "/" +
        EudmLonAction_Name(seq.main_lon_action());
    candidates->emplace_back(task_info.lane_id, std::move(ref_controls),
                             std::move(ref_traj), label);
    ADEBUG << "[MultiCandiOpt] EUDM candidate: lane=" << task_info.lane_id
           << ", label=" << label << ", eudm_cost=" << future.cost();
  }

  return candidates->size() > size_before;
}

void MultiCandiTrajOptimizer::UpdateObstacleTracking() {
  constexpr std::uint_fast8_t kAccFilterWindowSize = 10;
  constexpr double kMinTrackingSpeed = 0.1;

  const double current_time = pnc::Time::WallNowInSeconds();
  const double dt = (prev_frame_timestamp_ > 0.0)
                        ? (current_time - prev_frame_timestamp_)
                        : 0.0;

  // Collect all visible dynamic obstacle IDs across all reference lines
  // Use visible_ids both for dedup within this frame and for cleanup afterwards
  std::unordered_set<std::string> visible_ids;
  for (const auto& ref_pair : reference_line_map_) {
    const auto& ref_info = ref_pair.second;
    if (ref_info == nullptr) {
      continue;
    }
    for (const auto* obstacle :
         ref_info->path_decision()->obstacles().Items()) {
      if (obstacle == nullptr || obstacle->is_static() ||
          obstacle->is_virtual()) {
        continue;
      }
      if (obstacle->speed() < kMinTrackingSpeed) {
        continue;
      }
      // Each obstacle is shared across reference lines; only process once per frame
      if (!visible_ids.insert(obstacle->id()).second) {
        continue;
      }

      const double v_curr = obstacle->speed();
      auto it = tracked_obstacles_.find(obstacle->id());
      if (it != tracked_obstacles_.end()) {
        // Update existing tracked obstacle
        constexpr double kMinDt = 1e-3;
        if (dt > kMinDt) {
          const double raw_acc =
              pnc::Clamp((v_curr - it->second.prev_speed) / dt,
                         FLAGS_comfortable_longitudinal_acceleration_lower_bound,
                         0.0);
          it->second.estimated_acc =
              it->second.acc_filter.Update(raw_acc);
        }
        it->second.prev_speed = v_curr;
        it->second.current_speed = v_curr;
      } else {
        // New obstacle — initialize tracking
        tracked_obstacles_.emplace(
            obstacle->id(),
            TrackedObstacleState(v_curr, obstacle->acceleration(),
                                kAccFilterWindowSize));
      }
    }
  }

  // Remove obstacles that are no longer visible
  for (auto it = tracked_obstacles_.begin();
       it != tracked_obstacles_.end();) {
    if (visible_ids.count(it->first) == 0) {
      it = tracked_obstacles_.erase(it);
    } else {
      ++it;
    }
  }

  prev_frame_timestamp_ = current_time;
}

}  // namespace planning
}  // namespace deepway