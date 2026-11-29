/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/multi_candi_traj_optimizer.h"

#include <algorithm>
#include <cmath>
#include <bitset>
#include <limits>

#include "common/logger/logger.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/math/math_utils.h"
#include "common/util/util.h"
#include "common/frame/frame.h"
#include "common/thread_pool/thread_pool.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/util/coordinate.h"
#include "platoon/lead_vehicle.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/road_corridor.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/controller/pure_pursuit.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/path_speed_post_optimizer.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/visualization/debug_visualization.h"

namespace deepway {
namespace planning {

// 连续无正常解（复用上一帧或输出被拒候选）的帧数上限，超过则转紧急停车
constexpr int kMaxConsecutiveFallback = 5;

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

  evaluator_.Init(task_config_);
  path_speed_post_optimizer_.Init(internal_, task_config_, truck_config_);
}

void MultiCandiTrajOptimizer::Reset() {
  candidates_.clear();
  last_states_.clear();
  last_controls_.clear();
  last_pose_ = pnc::LocalizePose();
  consecutive_fallback_count_ = 0;
  leader_cross_stop_ = false;
  leader_cross_latched_ = false;
  leader_cross_clear_time_ = -1.0;
  leader_cross_history_ = 0;
  last_best_lane_id_.clear();
  closing_frames_.clear();
  closing_speed_.clear();
  approaching_frames_.clear();
  approaching_speed_.clear();
  track_ages_.clear();
  slow_overtakers_.clear();
  path_speed_post_optimizer_.Reset();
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

  if (task_config_.optimization_mode() ==
      MultiCandiTrajOptimizerConfig::TRACK_PATH_SPEED_POST_OPT) {
    const bool ok = ProcessPathSpeedPostOptimization(reference_line_info, frame);
    const double t_total_ms =
        (pnc::Time::WallNowInSeconds() - t_start) * 1000.0;
    ADEBUG << "[MultiCandiOpt] path-speed post mode prepare="
           << t_prepare_ms << "ms total=" << t_total_ms << "ms";
    return ok;
  }

  UpdateClosingVehicles(frame);
  UpdateApproachingVehicles(frame);
  UpdateTrackAges(frame);
  UpdateLeaderCrossStop(frame, reference_line_info);
  candidates_ = BuildCandidates(frame, reference_line_info);
  const double t_build_ms = (pnc::Time::WallNowInSeconds() - step_start) * 1000.0;
  step_start = pnc::Time::WallNowInSeconds();

  std::vector<std::vector<State>> all_optimized_states;
  std::vector<std::vector<Control>> all_optimized_controls;
  std::vector<std::vector<ConstraintProjection::StepBoundInfo>> all_step_bounds;
  std::vector<std::vector<ConstraintProjection::ObstacleBoundInfo>> all_obstacle_bounds;
  if (!SolveCandidates(frame, &candidates_, &all_optimized_states,
                       &all_optimized_controls, &all_step_bounds, &all_obstacle_bounds)) {
    // 候选全被拒时输出制动最强的被拒候选，上一帧轨迹未按当前障碍物检查
    // （L4-41839）；无完整解时才复用上一帧。
    reference_line_info->mutable_brake_risk_info()->fallback = true;
    if (OutputHardestBraking(reference_line_info)) {
      return true;
    }
    return FallbackToLastTrajectory(reference_line_info);
  }
  const double t_solve_ms = (pnc::Time::WallNowInSeconds() - step_start) * 1000.0;
  step_start = pnc::Time::WallNowInSeconds();

  if (!EvaluateAndOutput(frame, reference_line_info, all_optimized_states,
                         all_optimized_controls, all_step_bounds, all_obstacle_bounds)) {
    return false;
  }
  const double t_eval_ms = (pnc::Time::WallNowInSeconds() - step_start) * 1000.0;
  const double t_total_ms = (pnc::Time::WallNowInSeconds() - t_start) * 1000.0;

  ADEBUG << "[MultiCandiOpt] prepare=" << t_prepare_ms
         << "ms  build=" << t_build_ms
         << "ms  solve=" << t_solve_ms
         << "ms  eval=" << t_eval_ms
         << "ms  |  total=" << t_total_ms
         << "ms  candidates=" << candidates_.size();
  return true;
}

bool MultiCandiTrajOptimizer::ProcessPathSpeedPostOptimization(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    Frame* const frame) {
  std::vector<State> optimized_states;
  std::vector<Control> optimized_controls;
  if (!path_speed_post_optimizer_.Optimize(reference_line_info, frame,
                                           planning_start_point_, init_state_,
                                           &optimized_states,
                                           &optimized_controls)) {
    ADEBUG << "[MultiCandiOpt] path-speed post optimization skipped or failed, "
              "keep original path-speed trajectory.";
    return true;
  }

  if (!GetOptimizedTrajectory(optimized_states, optimized_controls,
                              reference_line_info)) {
    ADEBUG << "[MultiCandiOpt] failed to write path-speed post optimized "
              "trajectory, keep original path-speed trajectory.";
    return true;
  }
  DrawPathSpeedPostOptimizationDebugInfo(reference_line_info);

  last_best_lane_id_ = reference_line_info->path_id();
  last_states_ = std::move(optimized_states);
  last_controls_ = std::move(optimized_controls);
  last_pose_ = pnc::TruckStateProvider::localize_pose();
  consecutive_fallback_count_ = 0;
  ADEBUG << "[MultiCandiOpt] path-speed post optimization accepted, lane_id="
         << last_best_lane_id_;
  return true;
}

pnc::Chart* MultiCandiTrajOptimizer::FindDebugChart(
    const std::string& title) const {
  if (!internal_) {
    return nullptr;
  }
  pnc::Debug* const debug_info = internal_->mutable_debug_info();
  if (debug_info == nullptr) {
    return nullptr;
  }
  for (int i = 0; i < debug_info->charts_size(); ++i) {
    pnc::Chart* const chart = debug_info->mutable_charts(i);
    if (chart != nullptr && chart->title() == title) {
      return chart;
    }
  }
  return nullptr;
}

pnc::Line* MultiCandiTrajOptimizer::AddSctoDebugLine(
    pnc::Chart* const chart) const {
  if (chart == nullptr) {
    return nullptr;
  }
  pnc::Line* const line = chart->add_line();
  line->set_label("SCTO");
  (*line->mutable_properties())["color"] = "m";
  (*line->mutable_properties())["linestyle"] = "dashed";
  return line;
}

void MultiCandiTrajOptimizer::AddSctoPoint(
    pnc::Chart* const chart, pnc::Line* const line, const double x,
    const double y) const {
  if (chart == nullptr || line == nullptr || !std::isfinite(x) ||
      !std::isfinite(y)) {
    return;
  }
  pnc::Point2D* const point = line->add_point();
  point->set_x(x);
  point->set_y(y);

  auto* const options = chart->mutable_options();
  auto* const x_axis = options->mutable_x();
  auto* const y_axis = options->mutable_y();
  if (!x_axis->has_min() || x < x_axis->min()) {
    x_axis->set_min(x);
  }
  if (!x_axis->has_max() || x > x_axis->max()) {
    x_axis->set_max(x);
  }
  if (!y_axis->has_min() || y < y_axis->min()) {
    y_axis->set_min(y);
  }
  if (!y_axis->has_max() || y > y_axis->max()) {
    y_axis->set_max(y);
  }
}

double MultiCandiTrajOptimizer::GetSctoDebugReferenceS(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const pnc::PathPoint& path_point) const {
  if (reference_line_info == nullptr) {
    return truck_sl_.s() + path_point.s();
  }

  pnc::SLPoint sl_point;
  const bool projected =
      reference_line_info->reference_line().XYToSL(
          pnc::Vec2d(path_point.x(), path_point.y()), &sl_point);
  if (projected && std::isfinite(sl_point.s())) {
    return sl_point.s();
  }

  const double fallback_s = truck_sl_.s() + path_point.s();
  ADEBUG << "[MultiCandiOpt] failed to project SCTO debug point to "
            "reference-line s, fallback_s="
         << fallback_s << ", local_path_s=" << path_point.s();
  return fallback_s;
}

void MultiCandiTrajOptimizer::DrawPathSpeedPostOptimizationDebugInfo(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  if (reference_line_info == nullptr || !internal_) {
    return;
  }

  const auto& path_data = reference_line_info->path_data();
  const auto& planned_path = path_data.planned_path();
  const auto& speed_data = reference_line_info->speed_data();

  pnc::Chart* const s_theta_chart = FindDebugChart("s-theta");
  if (s_theta_chart != nullptr) {
    pnc::Line* const line = AddSctoDebugLine(s_theta_chart);
    for (const auto& point : planned_path) {
      AddSctoPoint(s_theta_chart, line,
                   GetSctoDebugReferenceS(reference_line_info, point),
                   point.theta());
    }
  } else {
    ADEBUG << "[MultiCandiOpt] missing s-theta chart for SCTO debug.";
  }

  pnc::Chart* const s_kappa_chart = FindDebugChart("s-kappa");
  if (s_kappa_chart != nullptr) {
    pnc::Line* const line = AddSctoDebugLine(s_kappa_chart);
    for (const auto& point : planned_path) {
      AddSctoPoint(s_kappa_chart, line,
                   GetSctoDebugReferenceS(reference_line_info, point),
                   point.kappa());
    }
  } else {
    ADEBUG << "[MultiCandiOpt] missing s-kappa chart for SCTO debug.";
  }

  pnc::Chart* const x_y_chart = FindDebugChart("x-y");
  if (x_y_chart != nullptr) {
    pnc::Line* const line = AddSctoDebugLine(x_y_chart);
    for (const auto& point : planned_path) {
      AddSctoPoint(x_y_chart, line, point.x(), point.y());
    }
  } else {
    ADEBUG << "[MultiCandiOpt] missing x-y chart for SCTO debug.";
  }

  pnc::Chart* const v_t_chart = FindDebugChart("v-t");
  if (v_t_chart != nullptr) {
    pnc::Line* const line = AddSctoDebugLine(v_t_chart);
    for (const auto& point : speed_data) {
      AddSctoPoint(v_t_chart, line, point.t(), point.v());
    }
  } else {
    ADEBUG << "[MultiCandiOpt] missing v-t chart for SCTO debug.";
  }

  pnc::Chart* const a_t_chart = FindDebugChart("a-t");
  if (a_t_chart != nullptr) {
    pnc::Line* const line = AddSctoDebugLine(a_t_chart);
    for (const auto& point : speed_data) {
      AddSctoPoint(a_t_chart, line, point.t(), point.a());
    }
  } else {
    ADEBUG << "[MultiCandiOpt] missing a-t chart for SCTO debug.";
  }

  pnc::Chart* const jerk_t_chart = FindDebugChart("jerk-t");
  if (jerk_t_chart != nullptr) {
    pnc::Line* const line = AddSctoDebugLine(jerk_t_chart);
    for (const auto& point : speed_data) {
      AddSctoPoint(jerk_t_chart, line, point.t(), point.da());
    }
  } else {
    ADEBUG << "[MultiCandiOpt] missing jerk-t chart for SCTO debug.";
  }
}

std::shared_ptr<ReferenceLineInfo> MultiCandiTrajOptimizer::ResolveReferenceLine(
    Frame* const frame, const std::string& lane_id,
    std::shared_ptr<ReferenceLineInfo> const fallback) const {
  if (frame == nullptr) {
    return fallback;
  }
  // PLATOON_FOLLOWING 找不到队长参考线时 target_lane_id 会留空。
  const std::string& id = lane_id.empty() ? frame->ego_lane_id() : lane_id;
  auto ref_line_info = frame->FindReferenceLineInfoById(id);
  return ref_line_info != nullptr ? ref_line_info : fallback;
}

bool MultiCandiTrajOptimizer::BuildCandidateFromFuture(
    Frame* const frame, const Future& future, const std::string& tag,
    std::shared_ptr<ReferenceLineInfo> const fallback,
    CandidateTrajectory* const candidate) const {
  if (future.realized_scenarios_size() == 0) {
    return false;
  }
  const auto& scenario = future.realized_scenarios(0);
  const auto& ego_trajectory = scenario.ego_trajectory();
  if (ego_trajectory.size() < 2) {
    return false;
  }

  // EUDM 与 MCTO 共用 frame->planning_start_point()，起点应当一致；偏差过大说明
  // 拿到的不是本帧的 EUDM 输出。
  constexpr double kMaxStartDeviation = 2.0;
  const double start_deviation =
      std::hypot(ego_trajectory.Get(0).path_point().x() - init_state_(0),
                 ego_trajectory.Get(0).path_point().y() - init_state_(1));
  if (start_deviation > kMaxStartDeviation) {
    AWARN << "[MultiCandiOpt] EUDM future " << tag
          << " start deviates from planning start point by " << start_deviation
          << "m, skipped.";
    return false;
  }

  if (!ResampleEudmTrajectory(ego_trajectory, &candidate->reference,
                              &candidate->controls)) {
    return false;
  }
  const auto& seq = future.action_sequence();
  candidate->ref_line_info =
      ResolveReferenceLine(frame, seq.target_lane_id(), fallback);
  if (candidate->ref_line_info == nullptr) {
    return false;
  }
  candidate->lane_id = candidate->ref_line_info->path_id();
  candidate->eudm_scenario = &scenario;
  const EudmLatAction lat_action = seq.main_lat_action();
  const auto ref_type =
      candidate->ref_line_info->reference_line().platoon_property().type;

  const auto* lead = LeadVehicle::Instance();
  const bool on_leader_path =
      ref_type ==
          PlatooningRefLineProperty::Type::LEADING_VEHICLE_CRUISE_PATH ||
      ref_type ==
          PlatooningRefLineProperty::Type::LEADING_VEHICLE_LANE_CHANGE_PATH;
  const bool leader_changing_lane = on_leader_path && lead != nullptr &&
                                    lead->is_valided() &&
                                    lead->is_lane_change();
  // 自车起点离领航车线超过半个车道：领航车已在其他车道，跟随即换道
  bool leader_in_other_lane = false;
  if (on_leader_path) {
    const auto& ref_line = candidate->ref_line_info->reference_line();
    pnc::SLPoint start_sl;
    double lane_left = 0.0;
    double lane_right = 0.0;
    if (ref_line.XYToSL(pnc::Vec2d(init_state_(0), init_state_(1)),
                        &start_sl) &&
        ref_line.GetLaneWidth(start_sl.s(), &lane_left, &lane_right)) {
      leader_in_other_lane =
          start_sl.l() > lane_left || start_sl.l() < -lane_right;
    }
  }
  if (leader_in_other_lane && !leader_changing_lane) {
    ADEBUG << "[MultiCandiOpt] " << tag
           << " follows a leader already in another lane, may cross lanes";
  }
  candidate->eudm_allow_cross_lane =
      leader_changing_lane || leader_in_other_lane ||
      lat_action == EudmLatAction::LANE_CHANGE_LEFT ||
      lat_action == EudmLatAction::LANE_CHANGE_RIGHT ||
      lat_action == EudmLatAction::NUDGE;
  candidate->eudm_cost = future.cost();
  candidate->is_borrow = (seq.main_lon_action() == EudmLonAction::BORROW);
  candidate->label = tag + "_" + EudmLatAction_Name(lat_action) + "/" +
                     EudmLonAction_Name(seq.main_lon_action());
  return true;
}

std::vector<CandidateTrajectory> MultiCandiTrajOptimizer::BuildCandidates(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  std::vector<CandidateTrajectory> candidates;
  const EudmData* const eudm_data = frame->eudm_data();
  if (eudm_data == nullptr) {
    AWARN << "[MultiCandiOpt] no EUDM data available.";
    return candidates;
  }

  std::unordered_set<std::string> accepted_signatures;
  for (int i = 0; i < eudm_data->opt_future_size(); ++i) {
    const Future& future = eudm_data->opt_future(i);
    if (!std::isfinite(future.cost())) {
      continue;
    }
    // 动作序列等价的 future 解出同一条轨迹，只保留一条
    if (!accepted_signatures
             .insert(ActionSequenceSignature(future.action_sequence()))
             .second) {
      continue;
    }
    CandidateTrajectory candidate;
    if (!BuildCandidateFromFuture(frame, future, "eudm#" + std::to_string(i),
                                  reference_line_info, &candidate)) {
      continue;
    }
    ADEBUG << "[MultiCandiOpt] candidate: lane=" << candidate.lane_id
           << ", label=" << candidate.label
           << ", eudm_cost=" << future.cost();
    candidates.push_back(std::move(candidate));
  }
  if (!candidates.empty() || !eudm_data->has_backup_future()) {
    return candidates;
  }

  CandidateTrajectory candidate;
  if (BuildCandidateFromFuture(frame, eudm_data->backup_future(), "backup",
                               reference_line_info, &candidate)) {
    AWARN << "[MultiCandiOpt] no feasible EUDM future, using the backup "
             "deceleration trajectory: lane=" << candidate.lane_id
          << ", label=" << candidate.label;
    candidates.push_back(std::move(candidate));
  }
  return candidates;
}

bool MultiCandiTrajOptimizer::SolveCandidates(
    Frame* const frame, std::vector<CandidateTrajectory>* const candidates,
    std::vector<std::vector<State>>* const all_optimized_states,
    std::vector<std::vector<Control>>* const all_optimized_controls,
    std::vector<std::vector<ConstraintProjection::StepBoundInfo>>* const all_step_bounds,
    std::vector<std::vector<ConstraintProjection::ObstacleBoundInfo>>* const all_obstacle_bounds) {
  all_optimized_states->clear();
  all_optimized_controls->clear();
  all_step_bounds->clear();
  all_obstacle_bounds->clear();
  hardest_states_.clear();
  hardest_controls_.clear();
  if (candidates->empty()) {
    return false;
  }

  const size_t num = candidates->size();
  std::vector<std::vector<State>> states(num);
  std::vector<std::vector<Control>> controls(num);
  std::vector<std::vector<ConstraintProjection::StepBoundInfo>> step_bounds(num);
  std::vector<std::vector<ConstraintProjection::ObstacleBoundInfo>> obstacle_bounds(num);
  std::vector<uint8_t> success(num, 0);
  std::vector<std::vector<std::string>> slow_ids(num);
  // 被出口检查拒绝的解，候选全被拒时从中选制动最强的
  std::vector<std::vector<State>> rejected_states(num);
  std::vector<std::vector<Control>> rejected_controls(num);

  Control u_prev_init;
  u_prev_init << planning_start_point_.a(),
      std::atan(planning_start_point_.path_point().kappa() *
                truck_config_.tractor_config().wheel_base());

  std::vector<std::future<void>> tasks;
  auto pool = deepway::pnc::ThreadPool::Instance();
  for (size_t i = 0; i < num; ++i) {
    tasks.push_back(pool->submit([&, i]() {
      const auto& candidate = (*candidates)[i];
      // 帧间一致性只是偏好：带它求解被拒时去掉重解，不因此使候选不可行
      for (const bool use_consistency : {true, false}) {
        AdmmIlqrSolver solver;
        solver.Init(internal_, task_config_);
        solver.SetEudmDecision(candidate.eudm_scenario,
                               candidate.eudm_allow_cross_lane);
        solver.SetClosingVehicles(&closing_speed_);
        solver.SetApproachingVehicles(&approaching_speed_);
        solver.SetTrackAges(&track_ages_);
        solver.SetSlowOvertakers(&slow_overtakers_);
        solver.set_use_consistency(use_consistency);
        success[i] = static_cast<uint8_t>(
            solver.Solve(init_state_, u_prev_init, candidate.controls,
                         candidate.reference, frame, candidate.ref_line_info,
                         &states[i], &controls[i]));
        slow_ids[i] = solver.slow_overtakers();
        if (success[i]) {
          step_bounds[i] = solver.GetStepBounds();
          obstacle_bounds[i] = solver.GetObstacleBounds();
        } else {
          std::vector<State> x;
          std::vector<Control> u;
          if (solver.GetCheckedTrajectory(&x, &u)) {
            rejected_states[i] = std::move(x);
            rejected_controls[i] = std::move(u);
          }
        }
        if (success[i] || !solver.used_consistency()) {
          break;
        }
        ADEBUG << "[MultiCandiOpt] " << candidate.label
               << " rejected with consistency, retry without";
      }
    }));
  }
  for (auto& task : tasks) {
    task.get();
  }
  slow_overtakers_.clear();
  for (const auto& ids : slow_ids) {
    slow_overtakers_.insert(ids.begin(), ids.end());
  }

  if (std::none_of(success.begin(), success.end(),
                   [](const uint8_t s) { return s != 0; })) {
    // 全被拒时路程最短的即制动最强
    double min_travel = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < num; ++i) {
      auto& x = rejected_states[i];
      if (x.empty() || !std::all_of(x.begin(), x.end(), [](const State& s) {
            return s.allFinite();
          })) {
        continue;
      }
      HoldLowestSpeed(&x, &rejected_controls[i]);
      const double travel = PathLength(x);
      if (travel < min_travel) {
        min_travel = travel;
        hardest_states_ = x;
        hardest_controls_ = rejected_controls[i];
        hardest_lane_id_ = (*candidates)[i].lane_id;
        hardest_label_ = (*candidates)[i].label;
      }
    }
  }

  std::vector<CandidateTrajectory> solved;
  for (size_t i = 0; i < num; ++i) {
    if (!success[i]) {
      continue;
    }
    solved.push_back(std::move((*candidates)[i]));
    all_optimized_states->push_back(std::move(states[i]));
    all_optimized_controls->push_back(std::move(controls[i]));
    all_step_bounds->push_back(std::move(step_bounds[i]));
    all_obstacle_bounds->push_back(std::move(obstacle_bounds[i]));
  }
  *candidates = std::move(solved);

  if (candidates->empty()) {
    AERROR << "All candidate trajectory optimizations failed.";
    return false;
  }
  return true;
}

bool MultiCandiTrajOptimizer::EvaluateAndOutput(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::vector<std::vector<State>>& all_optimized_states,
    const std::vector<std::vector<Control>>& all_optimized_controls,
    const std::vector<std::vector<ConstraintProjection::StepBoundInfo>>& all_step_bounds,
    const std::vector<std::vector<ConstraintProjection::ObstacleBoundInfo>>& all_obstacle_bounds) {
  const auto& obstacles = frame->obstacles();

  std::vector<EvaluatorCandidate> eval_candidates;
  for (int i = 0; i < static_cast<int>(candidates_.size()); ++i) {
    EvaluatorCandidate eval_cand;
    eval_cand.lane_id = candidates_[i].lane_id;
    eval_cand.label = candidates_[i].label;
    eval_cand.reference = candidates_[i].reference;
    eval_cand.states = all_optimized_states[i];
    eval_cand.controls = all_optimized_controls[i];
    eval_cand.eudm_scenario = candidates_[i].eudm_scenario;
    eval_cand.eudm_cost = candidates_[i].eudm_cost;
    eval_cand.is_borrow = candidates_[i].is_borrow;
    eval_candidates.push_back(eval_cand);
    ADEBUG << "Eval candidate " << i << ", lane_id: " << eval_cand.lane_id
           << ", label: " << eval_cand.label;
  }

  double target_speed = reference_line_info->cruise_speed();
  const auto* lead = LeadVehicle::Instance();
  if (frame->GetPlatoonLeaderReferenceLineInfo() != nullptr && lead != nullptr &&
      lead->is_valided() && std::isfinite(lead->speed()) &&
      lead->speed() >= 0.0) {
    target_speed = std::min(target_speed, lead->speed());
  }
  ADEBUG << "[MultiCandiOpt] target_speed=" << target_speed
         << " cruise=" << reference_line_info->cruise_speed();
  // Lane cruise (PLATOON_AUTONOMOUS_FOLLOW_STAGE): MCTO drops the platoon-stickiness terms
  // (LeaveLeader margin, platoon-follow cost); the PF/LK preference comes from EUDM via
  // ComputeEudmPreferenceCost instead.
  const bool is_lane_cruise = internal_ != nullptr &&
                                           internal_->planning_status().scenario_status().stage_type() ==
                                           pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE;
  int best_idx = evaluator_.Evaluate(
      frame, reference_line_info, obstacles, last_best_lane_id_, target_speed,
      internal_ ? &internal_->publishable_trajectory() : nullptr,
      is_lane_cruise, &eval_candidates);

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
    // 留作 EUDM 断供时的兜底
    last_states_ = all_optimized_states[target_index];
    last_controls_ = all_optimized_controls[target_index];
    last_pose_ = pnc::TruckStateProvider::localize_pose();
    consecutive_fallback_count_ = 0;
    ADEBUG << "last_best_lane_id_: " << last_best_lane_id_;

    // Draw EUDM-MCTO debug chart: EUDM #1 vs MCTO best
    DrawEudmMctoDebugInfo(internal_,
                          all_optimized_states[target_index],
                          frame,
                          candidates_[target_index].label);

    // Save step bounds for visualization
    last_step_bounds_ = all_step_bounds[target_index];
    last_obstacle_bounds_ = all_obstacle_bounds[target_index];
    SummarizeBrakeRisk(last_obstacle_bounds_, task_config_.time_step(),
                       reference_line_info->mutable_brake_risk_info());

    // Draw MCTO debug chart with constraints
    DrawMctoDebugInfo(internal_,
                      all_optimized_states[target_index], candidates_[target_index].ref_line_info,
                      last_step_bounds_, last_obstacle_bounds_,
                      task_config_.time_step());
  }

  // Draw EUDM top candidates debug chart from raw EUDM data (always, regardless of best_idx)
  DrawEudmTopCandidatesDebugInfo(internal_, frame, 3);

  return true;
}

bool MultiCandiTrajOptimizer::OutputHardestBraking(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  if (hardest_states_.empty()) {
    return false;
  }
  // 与复用一同计数，达到上限转紧急停车；被拒候选制动强于急停时仍用它
  ++consecutive_fallback_count_;
  const double travel = PathLength(hardest_states_);
  const double t = (hardest_states_.size() - 1) * task_config_.time_step();
  const double v0 = std::max(0.0, init_state_(3));
  const double decel = EmergencyStopDecel();
  const double t_stop = std::min(t, v0 / decel);
  const double stop_travel = v0 * t_stop - 0.5 * decel * t_stop * t_stop;
  if (consecutive_fallback_count_ > kMaxConsecutiveFallback &&
      travel >= stop_travel) {
    AERROR << "[MultiCandiOpt] all candidates rejected for "
           << consecutive_fallback_count_
           << " consecutive frames, emergency stop.";
    last_states_.clear();
    last_controls_.clear();
    return GenerateEmergencyStopTrajectory(reference_line_info);
  }
  if (!GetOptimizedTrajectory(hardest_states_, hardest_controls_,
                              reference_line_info)) {
    return false;
  }
  AWARN << "[MultiCandiOpt] all candidates rejected, output the hardest "
           "braking one: lane="
        << hardest_lane_id_ << ", label=" << hardest_label_
        << ", travel=" << travel << "m (emergency stop " << stop_travel
        << "m), consecutive=" << consecutive_fallback_count_;
  last_best_lane_id_ = hardest_lane_id_;
  last_states_ = std::move(hardest_states_);
  last_controls_ = std::move(hardest_controls_);
  last_pose_ = pnc::TruckStateProvider::localize_pose();
  return true;
}

void MultiCandiTrajOptimizer::HoldLowestSpeed(
    std::vector<State>* const states,
    std::vector<Control>* const controls) const {
  auto& x = *states;
  auto& u = *controls;
  if (x.size() != u.size() + 1) {
    return;
  }
  const int last = static_cast<int>(x.size()) - 1;
  int low = 0;
  for (int k = 1; k <= last; ++k) {
    if (x[k](3) < x[low](3)) {
      low = k;
    }
  }
  if (low == last) {
    return;
  }
  const double v = std::max(0.0, x[low](3));
  const double step = v * task_config_.time_step();
  const std::vector<State> path(x.begin() + low, x.end());
  const std::vector<Control> path_u(u.begin() + low, u.end());
  double offset = 0.0;  // 在 path[j]、path[j + 1] 这段上走了多远
  size_t j = 0;
  for (int k = low; k < last; ++k) {
    offset += step;
    double seg = (path[j + 1].head<2>() - path[j].head<2>()).norm();
    while (offset > seg && j + 2 < path.size()) {
      offset -= seg;
      ++j;
      seg = (path[j + 1].head<2>() - path[j].head<2>()).norm();
    }
    const double r = seg > 1e-6 ? std::min(1.0, offset / seg) : 0.0;
    x[k + 1] = path[j] + r * (path[j + 1] - path[j]);
    x[k + 1](2) = path[j](2) + r * pnc::AngleDiff(path[j](2), path[j + 1](2));
    x[k + 1](3) = v;
    u[k] << 0.0, path_u[j](1);
  }
}

double MultiCandiTrajOptimizer::PathLength(const std::vector<State>& states) {
  double length = 0.0;
  for (size_t k = 1; k < states.size(); ++k) {
    length += (states[k].head<2>() - states[k - 1].head<2>()).norm();
  }
  return length;
}

void MultiCandiTrajOptimizer::SummarizeBrakeRisk(
    const std::vector<ConstraintProjection::ObstacleBoundInfo>& bounds,
    const double time_step, BrakeRiskInfo* const risk) {
  using Action = ObstacleTreatment::Action;
  using Reason = ObstacleTreatment::Reason;
  using Kind = BrakeRiskObstacle::Kind;
  risk->obstacles.clear();
  for (const auto& b : bounds) {
    if (b.action != Action::kYield && b.action != Action::kStop) {
      continue;
    }
    Kind kind;
    if (b.reason == Reason::kCutIn) {
      kind = Kind::kCutIn;
    } else if (b.reason == Reason::kClosingSqueeze) {
      kind = Kind::kClosingSqueeze;
    } else if (b.reason == Reason::kNoRoom) {
      kind = Kind::kNoRoom;
    } else if (b.reason == Reason::kStoppedInPath) {
      kind = Kind::kStoppedInPath;
    } else {
      continue;
    }
    BrakeRiskObstacle obs;
    obs.id = b.obstacle_id;
    obs.kind = kind;
    obs.conflict_time = std::max(b.first_step, 0) * time_step;
    risk->obstacles.push_back(obs);
  }
}

double MultiCandiTrajOptimizer::EmergencyStopDecel() {
  // 舒适减速下限的一半
  return std::abs(FLAGS_comfortable_longitudinal_acceleration_lower_bound / 2);
}

void MultiCandiTrajOptimizer::UpdateLeaderCrossStop(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  // 后轴在外 1 m 即半个车身以上压在路沿外，实际不可能，按 EM 边界给错处理
  constexpr double kCrossMargin = 1.0;   // m
  constexpr double kStopSpeed = 0.2;     // m/s
  constexpr double kReleaseTime = 2.0;   // s
  // Brake while any of the last 3 frames crossed; latch only when 3 of the last 5
  // did, so a one-frame EM glitch does not hold the stop (L4-46209)
  constexpr unsigned int kBrakeMask = 0x7;    // last 3 frames
  constexpr unsigned int kHistoryMask = 0x1F;  // last 5 frames
  constexpr int kLatchFrames = 3;
  // Not driving autonomously: drop the lock. Set while driving manually it never
  // releases (ego never stops) and brakes right after activation (L4-46209).
  const auto hnp = frame->GetHNPStatus();
  if (hnp != pnc::HNPStatus::HNP_CONTROL && hnp != pnc::HNPStatus::HNP_MRM_1 &&
      hnp != pnc::HNPStatus::HNP_MRM_2 && hnp != pnc::HNPStatus::HNP_MRM_3) {
    leader_cross_stop_ = false;
    leader_cross_latched_ = false;
    leader_cross_clear_time_ = -1.0;
    leader_cross_history_ = 0;
    return;
  }
  const auto* lead = LeadVehicle::Instance();
  const auto& geometry =
      reference_line_info->reference_line().road_boundary_geometry();
  const auto leader_info = frame->GetPlatoonLeaderReferenceLineInfo();
  bool crossed = false;
  if (leader_info != nullptr && lead != nullptr && lead->is_valided() &&
      geometry != nullptr) {
    // current_localize 已是牵引车后轴，换到当帧车体系
    const auto leader_pose = lead->current_localize();
    double x = leader_pose.x();
    double y = leader_pose.y();
    if (!FLAGS_use_utm_coordinate) {
      const auto pose = pnc::TruckStateProvider::localize_pose();
      pnc::TransformLocalToVehicleCoord(pose.x, pose.y, pose.heading, &x, &y);
    }
    // 领航车走过的路：自车起点沿 9999 到领航车
    const auto& line = leader_info->reference_line();
    pnc::SLPoint ego_sl;
    pnc::SLPoint lead_sl;
    std::vector<Position> leader_path{init_state_.head<2>()};
    if (line.XYToSL(pnc::Vec2d(init_state_(0), init_state_(1)), &ego_sl) &&
        line.XYToSL(pnc::Vec2d(x, y), &lead_sl)) {
      for (const auto& p : line.reference_points()) {
        if (p.s() > ego_sl.s() && p.s() < lead_sl.s()) {
          leader_path.emplace_back(p.x(), p.y());
        }
      }
    }
    leader_path.emplace_back(x, y);
    double outside = 0.0;
    bool left = false;
    crossed = RoadCorridor::LeaderOutsideHardBoundary(
        *geometry, leader_path, kCrossMargin, &outside, &left);
    if (crossed) {
      AERROR << "[MultiCandiOpt] leader crossed hard boundary: side="
             << (left ? "left" : "right") << ", outside=" << outside
             << "m, leader=(" << x << ", " << y << ")";
    }
  }
  leader_cross_history_ =
      ((leader_cross_history_ << 1) | (crossed ? 1u : 0u)) & kHistoryMask;
  const int recent =
      static_cast<int>(std::bitset<5>(leader_cross_history_).count());
  if (!leader_cross_latched_ && recent >= kLatchFrames) {
    leader_cross_latched_ = true;
    AERROR << "[MultiCandiOpt] leader crossed hard boundary in " << recent
           << " of last 5 frames, latch stop";
  }
  if (crossed) {
    leader_cross_stop_ = true;
    leader_cross_clear_time_ = -1.0;
    return;
  }
  if (!leader_cross_latched_) {
    leader_cross_stop_ = (leader_cross_history_ & kBrakeMask) != 0;
    return;
  }
  // 没停稳不计时，刹停过程中不放开
  if (pnc::TruckStateProvider::speed() > kStopSpeed) {
    leader_cross_clear_time_ = -1.0;
    return;
  }
  const double now = pnc::Time::NowInSeconds();
  if (leader_cross_clear_time_ < 0.0) {
    leader_cross_clear_time_ = now;
  }
  if (now - leader_cross_clear_time_ >= kReleaseTime) {
    leader_cross_stop_ = false;
    leader_cross_latched_ = false;
    leader_cross_clear_time_ = -1.0;
    leader_cross_history_ = 0;
    AINFO << "[MultiCandiOpt] leader back inside hard boundary, release stop";
  }
}

void MultiCandiTrajOptimizer::BrakeAlongPath(
    std::vector<State>* const states, std::vector<Control>* const controls) {
  auto& x = *states;
  auto& u = *controls;
  if (x.size() < 2 || x.size() != u.size() + 1) {
    return;
  }
  const std::vector<State> path = x;
  const std::vector<Control> path_u = u;
  std::vector<double> path_s(path.size(), 0.0);
  for (size_t k = 1; k < path.size(); ++k) {
    path_s[k] =
        path_s[k - 1] + (path[k].head<2>() - path[k - 1].head<2>()).norm();
  }
  const double dt = task_config_.time_step();
  const double decel = EmergencyStopDecel();
  double v = std::max(0.0, path[0](3));
  double a = planning_start_point_.a();
  double s = 0.0;
  size_t j = 0;
  for (size_t k = 0; k + 1 < path.size(); ++k) {
    double acc = -decel;
    if (v < 0.1) {
      acc = 0.0;
      v = 0.0;
    } else {
      LimitLongitudinalControl(dt, a, &acc);
    }
    double v_next = std::max(0.0, v + acc * dt);
    double s_next = s + 0.5 * (v + v_next) * dt;
    // 原轨迹同一时刻走得更少就照原轨迹
    if (s_next > path_s[k + 1]) {
      s_next = path_s[k + 1];
      v_next = std::max(0.0, path[k + 1](3));
      acc = (v_next - v) / dt;
    }
    while (j + 2 < path.size() && path_s[j + 1] < s_next) {
      ++j;
    }
    const double seg = path_s[j + 1] - path_s[j];
    const double r =
        seg > 1e-6 ? pnc::Clamp((s_next - path_s[j]) / seg, 0.0, 1.0) : 0.0;
    x[k + 1] = path[j] + r * (path[j + 1] - path[j]);
    x[k + 1](2) = path[j](2) + r * pnc::AngleDiff(path[j](2), path[j + 1](2));
    x[k + 1](3) = v_next;
    u[k] << acc, path_u[j](1);
    v = v_next;
    a = acc;
    s = s_next;
  }
}

bool MultiCandiTrajOptimizer::FallbackToLastTrajectory(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  // 连续断供时外推越久越不可信，超过上限转紧急停车
  const int shift = 1;  // 规划周期与 time_step 同为 0.1s，平移一个点

  ++consecutive_fallback_count_;
  if (consecutive_fallback_count_ > kMaxConsecutiveFallback ||
      static_cast<int>(last_states_.size()) <= shift + 1) {
    AERROR << "[MultiCandiOpt] no usable EUDM trajectory for "
           << consecutive_fallback_count_
           << " consecutive frames, emergency stop.";
    last_states_.clear();
    last_controls_.clear();
    return GenerateEmergencyStopTrajectory(reference_line_info);
  }

  // 上一帧轨迹在上一帧车体系下，需换到当帧
  const pnc::LocalizePose pose = pnc::TruckStateProvider::localize_pose();
  if (!FLAGS_use_utm_coordinate && last_pose_.is_valid && pose.is_valid) {
    const double dpsi = pnc::NormalizeAngle(pose.heading - last_pose_.heading);
    for (auto& s : last_states_) {
      pnc::PathPointPropagate(last_pose_, pose, &s(0), &s(1));
      s(2) -= dpsi;
    }
  }
  last_pose_ = pose;

  // 去掉已走过的头部，尾部按最后一个控制量外推补齐
  std::vector<State> states(last_states_.begin() + shift, last_states_.end());
  std::vector<Control> controls(last_controls_.begin() + shift,
                                last_controls_.end());
  ADEBUG << "[MultiCandiOpt] fallback to last trajectory, consecutive="
         << consecutive_fallback_count_ << ", states.size=" << states.size()
         << ", controls.size=" << controls.size();
  BicycleModel dynamics;
  dynamics.Init(task_config_.time_step(),
                truck_config_.tractor_config().wheel_base());
  while (static_cast<int>(controls.size()) < task_config_.horizon()) {
    controls.push_back(controls.back());
  }
  while (static_cast<int>(states.size()) < task_config_.horizon() + 1) {
    states.push_back(
        dynamics.Step(states.back(), controls[states.size() - 1]));
  }

  AWARN << "[MultiCandiOpt] reuse last trajectory, consecutive="
        << consecutive_fallback_count_;
  if (!GetOptimizedTrajectory(states, controls, reference_line_info)) {
    return GenerateEmergencyStopTrajectory(reference_line_info);
  }
  last_states_ = std::move(states);
  last_controls_ = std::move(controls);
  return true;
}

void MultiCandiTrajOptimizer::Prepare(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    Frame* const frame) {
  planning_start_point_ = frame->planning_start_point();
  // Snap numerical speed residue to zero before initializing MCTO.
  // Stitching can carry tiny positive speeds across frames and repeatedly
  // regenerate tiny braking accelerations through the a >= -v/dt bound.
  // This is a numerical cleanup threshold, not a standstill threshold.
  constexpr double kNumericalZeroSpeed = 1e-9;  // m/s
  const double start_speed = planning_start_point_.v();
  if (start_speed >= 0.0 && start_speed < kNumericalZeroSpeed) {
    planning_start_point_.set_v(0.0);
  }
  init_state_ << planning_start_point_.path_point().x(),
      planning_start_point_.path_point().y(),
      planning_start_point_.path_point().theta(), planning_start_point_.v();

  pnc::Vec2d truck_xy{init_state_(0), init_state_(1)};
  reference_line_info->reference_line().XYToSL(truck_xy, &truck_sl_);
}

void MultiCandiTrajOptimizer::UpdateClosingVehicles(Frame* const frame) {
  // 朝自车的横向速度超过此值且连续若干帧（约 0.3 s）才算向自车靠近
  constexpr double kClosingLatSpeed = 0.15;  // m/s
  constexpr int kClosingFrames = 3;
  // 只看自车附近的车
  constexpr double kClosingRangeS = 30.0;  // m
  constexpr double kClosingRangeL = 6.0;   // m

  closing_speed_.clear();
  if (frame->ego_lane_id() != closing_lane_id_) {
    closing_l_hist_.clear();
    closing_lane_id_ = frame->ego_lane_id();
  }
  const auto lane = frame->ego_lane_id().empty()
                        ? nullptr
                        : frame->FindReferenceLineInfoById(frame->ego_lane_id());
  pnc::SLPoint ego_sl;
  if (lane == nullptr ||
      !lane->reference_line().XYToSL(
          pnc::Vec2d(init_state_(0), init_state_(1)), &ego_sl)) {
    closing_frames_.clear();
    closing_l_hist_.clear();
    return;
  }
  const auto& ref_line = lane->reference_line();
  const double now = frame->planning_start_time();
  std::unordered_map<std::string, int> frames;
  LatHistory hist;
  for (const Obstacle* obs : frame->obstacles()) {
    if (obs == nullptr || obs->is_occ() || obs->is_static()) {
      continue;
    }
    const auto& po = obs->perception_obstacle();
    pnc::SLPoint sl;
    if (!ref_line.XYToSL(pnc::Vec2d(po.position().x(), po.position().y()),
                         &sl) ||
        std::abs(sl.s() - ego_sl.s()) > kClosingRangeS ||
        std::abs(sl.l() - ego_sl.l()) > kClosingRangeL) {
      continue;
    }
    const double l_rate =
        LatRate(obs->id(), now, sl.l(), &closing_l_hist_, &hist);
    // 横向速度按车道方向量，不按自车航向：小航向偏差在高速下会带来明显横速
    const pnc::Vec2d dir =
        pnc::Vec2d::CreateUnitVec2d(ref_line.GetReferencePoint(sl.s()).theta());
    const double v_lat =
        dir.CrossProd(pnc::Vec2d(po.velocity().x(), po.velocity().y()));
    double v_close = sl.l() < ego_sl.l() ? v_lat : -v_lat;
    if (v_close < kClosingLatSpeed) {
      continue;
    }
    // Position must agree with the velocity (see LatRate)
    if (std::isnan(l_rate)) {
      continue;
    }
    v_close = std::min(v_close, sl.l() < ego_sl.l() ? l_rate : -l_rate);
    if (v_close < kClosingLatSpeed) {
      continue;
    }
    const auto it = closing_frames_.find(obs->id());
    const int n = (it == closing_frames_.end() ? 0 : it->second) + 1;
    frames[obs->id()] = n;
    if (n >= kClosingFrames) {
      closing_speed_[obs->id()] = v_close;
      ADEBUG << "[MultiCandiOpt] obst " << obs->id() << " closing in on ego at "
             << v_close << "m/s for " << n << " frames";
    }
  }
  closing_frames_ = std::move(frames);
  closing_l_hist_ = std::move(hist);
}

double MultiCandiTrajOptimizer::LatRate(const std::string& key,
                                        const double now, const double l,
                                        LatHistory* const prev,
                                        LatHistory* const cur) {
  // The velocity heading of long trucks can be off by ~2 deg, i.e. 0.6 m/s of
  // fake lateral speed at 80 km/h, while l hardly moves (L4-47549)
  constexpr double kWindow = 1.0;   // s
  constexpr double kMinSpan = 0.5;  // s
  auto& h = (*cur)[key];
  const auto old = prev->find(key);
  if (old != prev->end() && !old->second.empty() &&
      old->second.back().first < now) {
    h = std::move(old->second);
  }
  h.emplace_back(now, l);
  while (h.size() > 1 && now - h.front().first > kWindow + 1e-3) {
    h.pop_front();
  }
  const double span = now - h.front().first;
  return span < kMinSpan ? std::numeric_limits<double>::quiet_NaN()
                         : (h.back().second - h.front().second) / span;
}

void MultiCandiTrajOptimizer::UpdateTrackAges(Frame* const frame) {
  TrackAges ages;
  for (const Obstacle* obs : frame->obstacles()) {
    if (obs == nullptr || obs->is_occ()) {
      continue;
    }
    const auto it = track_ages_.find(obs->id());
    ages[obs->id()] = (it == track_ages_.end() ? 0 : it->second) + 1;
  }
  track_ages_ = std::move(ages);
}

void MultiCandiTrajOptimizer::UpdateApproachingVehicles(Frame* const frame) {
  // 口径同 UpdateClosingVehicles
  constexpr double kApproachLatSpeed = 0.15;  // m/s
  constexpr int kApproachFrames = 3;
  // 2.5 s 内要切进来的车可能在前方较远处，范围比挤压车放宽
  constexpr double kApproachRangeFront = 60.0;  // m
  constexpr double kApproachRangeBack = 30.0;   // m
  constexpr double kApproachRangeL = 8.0;       // m

  approaching_speed_.clear();
  const pnc::Vec2d ego_xy(init_state_(0), init_state_(1));
  const double now = frame->planning_start_time();
  std::unordered_map<std::string, int> frames;
  LatHistory hist;
  for (const auto& ref_info : frame->GetReferenceLineInfos()) {
    if (ref_info == nullptr) {
      continue;
    }
    const auto& ref_line = ref_info->reference_line();
    pnc::SLPoint ego_sl;
    if (!ref_line.XYToSL(ego_xy, &ego_sl)) {
      continue;
    }
    for (const Obstacle* obs : frame->obstacles()) {
      if (obs == nullptr || obs->is_occ() || obs->is_static()) {
        continue;
      }
      const auto& po = obs->perception_obstacle();
      const pnc::Vec2d xy(po.position().x(), po.position().y());
      // 先按直线距离粗筛，少做投影
      if (xy.DistanceTo(ego_xy) > kApproachRangeFront + kApproachRangeL) {
        continue;
      }
      pnc::SLPoint sl;
      if (!ref_line.XYToSL(xy, &sl) ||
          sl.s() - ego_sl.s() > kApproachRangeFront ||
          ego_sl.s() - sl.s() > kApproachRangeBack ||
          std::abs(sl.l()) > kApproachRangeL) {
        continue;
      }
      const pnc::Vec2d dir = pnc::Vec2d::CreateUnitVec2d(
          ref_line.GetReferencePoint(sl.s()).theta());
      const double v_lat =
          dir.CrossProd(pnc::Vec2d(po.velocity().x(), po.velocity().y()));
      const std::string key =
          ConstraintProjection::ApproachKey(ref_line.id(), obs->id());
      const double l_rate =
          LatRate(key, now, sl.l(), &approach_l_hist_, &hist);
      double v_close = sl.l() < 0.0 ? v_lat : -v_lat;
      if (v_close < kApproachLatSpeed || std::isnan(l_rate)) {
        continue;
      }
      // Position must agree with the velocity (see LatRate, L4-47472)
      v_close = std::min(v_close, sl.l() < 0.0 ? l_rate : -l_rate);
      if (v_close < kApproachLatSpeed) {
        continue;
      }
      const auto it = approaching_frames_.find(key);
      const int n = (it == approaching_frames_.end() ? 0 : it->second) + 1;
      frames[key] = n;
      if (n >= kApproachFrames) {
        approaching_speed_[key] = v_close;
      }
    }
  }
  approaching_frames_ = std::move(frames);
  approach_l_hist_ = std::move(hist);
}

void MultiCandiTrajOptimizer::LimitLongitudinalControl(double dt,
                                                       double last_acc,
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
    const std::vector<State>& in_state,
    const std::vector<Control>& in_control,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  // 领航车越过硬边界：所有输出都沿原路径刹停
  std::vector<State> braked_state;
  std::vector<Control> braked_control;
  if (leader_cross_stop_) {
    braked_state = in_state;
    braked_control = in_control;
    BrakeAlongPath(&braked_state, &braked_control);
  }
  const auto& optimized_state = leader_cross_stop_ ? braked_state : in_state;
  const auto& optimized_control =
      leader_cross_stop_ ? braked_control : in_control;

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
      // 起点 dkappa 取自规划起点，避免 UpdatePlannedPath 依赖 PATH_OPTIMIZER 的
      // reference_points_。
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
  reference_line_info->mutable_brake_risk_info()->fallback = true;

  constexpr double kEmergencyStopDuration = 8.0;  // 8 seconds
  const double dt = task_config_.time_step();
  const int horizon = static_cast<int>(kEmergencyStopDuration / dt);
  
  const double emergency_decel = EmergencyStopDecel();
  
  std::vector<State> emergency_states;
  std::vector<Control> emergency_controls;
  emergency_states.reserve(horizon + 1);
  emergency_controls.reserve(horizon);
  
  emergency_states.push_back(init_state_);
  
  std::vector<pnc::PathPoint> target_path =
      reference_line_info->reference_line().reference_points();

  // 紧急停车只需要横向跟线与运动学推演，不涉及 IDM。
  PurePursuitController pp;
  pp.Init(truck_config_.tractor_config().wheel_base(),
          task_config_.pure_pursuit_configs().lookahead_dist_ratio(),
          task_config_.pure_pursuit_configs().min_lookahead_dist());
  BicycleModel dynamics;
  dynamics.Init(dt, truck_config_.tractor_config().wheel_base());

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
    pp.ComputeControlCommand(target_path, current_state, &steer_angle);
    LimitLateralControl(dt, current_v, last_steer, &steer_angle);
    
    // Create control vector
    Control control_vec;
    control_vec << desired_acc, steer_angle;
    emergency_controls.push_back(control_vec);
    
    // Forward simulate dynamics
    State next_state = dynamics.Step(current_state, control_vec);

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

    // l 与 velocity_regular（叉积，正值指向左侧）同号说明障碍物在远离车道中心线，
    // 不视为横穿行人。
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

std::string MultiCandiTrajOptimizer::ActionSequenceSignature(
    const ActionSequence& seq) {
  std::string sig;
  sig.reserve(seq.dcp_actions_size() * 6);
  for (const auto& act : seq.dcp_actions()) {
    // 时长为 0 的层不产生仿真步，计入签名会把同一条轨迹判成两条（EUDM 末层常为 0）
    if (act.during_time() <= pnc::kMathEpsilon) {
      continue;
    }
    sig += std::to_string(static_cast<int>(act.lat_action()));
    sig += ':';
    sig += std::to_string(static_cast<int>(act.lon_action()));
    sig += '|';
  }
  return sig;
}

bool MultiCandiTrajOptimizer::ResampleEudmTrajectory(
    const EudmTrajectory& ego_trajectory, std::vector<State>* const ref_traj,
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
    if (k == 0) {
      ADEBUG << "[MultiCandiOpt] EUDM trajectory start: t=" << t0
             << ", x=" << state(0) << ", y=" << state(1)
             << ", theta=" << state(2) << ", v=" << state(3); 
    }
    if (k > 0) {
      // ref_controls[k-1] 作用于 [t_{k-1}, t_k]，取该区间中点处的控制。
      Control control;
      SampleEudmControl(ego_trajectory, t0 + (k - 0.5) * dt, &control);
      ref_controls->push_back(control);
      if (k % 5 == 0 || k == horizon) {
        ADEBUG << "[MultiCandiOpt] EUDM traj: t=" << t0 + (k - 0.5) * dt
               << ", a=" << control(0) << ", delta=" << control(1)
               << ", x=" << state(0) << ", y=" << state(1)
               << ", theta=" << state(2) << ", v=" << state(3);
      }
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

}  // namespace planning
}  // namespace deepway
