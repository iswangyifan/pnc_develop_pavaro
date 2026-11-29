/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <limits>
#include <cmath>

#include "common/logger/logger.h"
#include "common/time/time.h"
#include "common/math/math_utils.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/evaluator/trajectory_evaluator.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/obstacle_selector.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/math/box2d.h"
#include "common/planning_gflags/planning_gflags.h"
#include "platoon/lead_vehicle.h"

namespace deepway {
namespace planning {

using pnc::Vec2d;
using pnc::Box2d;

void TrajectoryEvaluator::Init(
    const MultiCandiTrajOptimizerConfig& task_config) {
  task_config_ = task_config;
  weights_ = task_config.evaluate_weights();
  truck_config_ = pnc::TruckConfigProvider::GetConfig();

  truck_length_ = truck_config_.tractor_config().length();
  // if (pnc::TruckStateProvider::is_trailer_jointed()) {
  //   truck_length_ = truck_config_.tractor_config().length() -
  //                   truck_config_.tractor_config().back_overhang_length() +
  //                   truck_config_.trailer_config().length() -
  //                   truck_config_.trailer_config().front_overhang_length();
  // }
  truck_width_ = truck_config_.tractor_config().width();
  rear_axle_to_center_ = truck_config_.tractor_config().rear_axle_to_center();
}

int TrajectoryEvaluator::Evaluate(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::vector<const Obstacle*>& obstacles,
    const std::string& last_best_lane_id, double target_speed,
    const DiscretizedTrajectory* prev_trajectory,
    bool is_lane_cruise,
    std::vector<EvaluatorCandidate>* const candidates) {
  int best_index = -1;
  double min_cost = std::numeric_limits<double>::max();
  // 跟着领航车走时，领航车线候选可用就不去别的车道：被加塞车挡住时别的车道
  // Progress 大得多，会回原车道（L4-43068）
  const bool on_leader_path = OnLeaderPath(frame, *candidates);
  bool leader_line_valid = false;
  int kept_index = -1;
  double kept_cost = std::numeric_limits<double>::max();

  double evaluate_start_time = pnc::Time::WallNowInSeconds();

  // EUDM 偏好项比的是同一帧内的相对优劣，先取本帧最优 future 的代价作基准。
  double best_eudm_cost = std::numeric_limits<double>::max();
  for (const auto& candi : *candidates) {
    best_eudm_cost = std::min(best_eudm_cost, candi.eudm_cost);
  }
  // EUDM 明确首选借道（BORROW）时，其为绕行主动限低速，Progress 代价必然
  // 远逊于未减速的普通候选；只要该借道候选通过求解与有效性检查，评估器不再
  // 因 Progress 优势翻回普通候选（L4-47875）。
  bool eudm_prefers_borrow = false;
  for (const auto& candi : *candidates) {
    if (candi.is_borrow && candi.eudm_cost <= best_eudm_cost + 1e-6) {
      eudm_prefers_borrow = true;
      break;
    }
  }
  int borrow_index = -1;
  double borrow_cost = std::numeric_limits<double>::max();

  for (size_t i = 0; i < candidates->size(); ++i) {
    const auto candi_ref_line =
        frame->FindReferenceLineInfoById(candidates->at(i).lane_id);
    if (!CheckTrajectoryValid(
            candidates->at(i).states,
            candi_ref_line == nullptr ? nullptr
                                      : &candi_ref_line->reference_line())) {
      ADEBUG << "Candidate " << i << " (" << candidates->at(i).lane_id
             << ") trajectory invalid.";
      continue;
    }

    // 障碍物集合与预测来源按候选区分（各自来自不同 EUDM future）；开关关闭时用
    // 原始预测。
    const EudmScenario* scenario =
        task_config_.evaluator_use_eudm_prediction()
            ? candidates->at(i).eudm_scenario
            : nullptr;
    std::vector<const Obstacle*> filtered_obstacles =
        FilterObstacles(frame, obstacles, scenario);

    // if (CheckCollision(candidates->at(i).states, filtered_obstacles,
    //                    scenario)) {
    //   ADEBUG << "Candidate " << i << " (" << candidates->at(i).lane_id
    //          << ") collision detected.";
    //   continue;
    // }

    double cost = EvaluateSingleTrajectory(
        frame, reference_line_info, filtered_obstacles, scenario,
        last_best_lane_id, best_eudm_cost, target_speed, prev_trajectory,
        is_lane_cruise, &candidates->at(i));

    if (cost < min_cost) {
      min_cost = cost;
      best_index = static_cast<int>(i);
    }
    if (eudm_prefers_borrow && candidates->at(i).is_borrow &&
        cost < borrow_cost) {
      borrow_cost = cost;
      borrow_index = static_cast<int>(i);
    }
    if (on_leader_path && !LeavesLeader(frame, candidates->at(i).lane_id)) {
      leader_line_valid =
          leader_line_valid ||
          candidates->at(i).lane_id ==
              frame->GetPlatoonLeaderReferenceLineInfo()->path_id();
      if (cost < kept_cost) {
        kept_cost = cost;
        kept_index = static_cast<int>(i);
      }
    }
  }
  if (eudm_prefers_borrow && borrow_index >= 0) {
    if (borrow_index != best_index) {
      ADEBUG << "Candidate " << best_index << " ("
             << candidates->at(best_index).label
             << ") overrides EUDM BORROW, keep candidate " << borrow_index
             << " (" << candidates->at(borrow_index).label << ")";
      best_index = borrow_index;
      min_cost = borrow_cost;
    }
  } else if (leader_line_valid && kept_index != best_index) {
    ADEBUG << "Lane " << candidates->at(best_index).lane_id
           << " leaves the leader path, keep lane "
           << candidates->at(kept_index).lane_id;
    best_index = kept_index;
    min_cost = kept_cost;
  }
  if (best_index != -1) {
    ADEBUG << "Best lane_id: " << candidates->at(best_index).lane_id
           << ", cost: " << min_cost << ", candidate index: " << best_index;
  } else {
    ADEBUG << "No valid candidate found.";
  }

  ADEBUG << "Evaluate time cost: "
         << (pnc::Time::WallNowInSeconds() - evaluate_start_time) * 1000 << " ms";

  return best_index;
}

double TrajectoryEvaluator::EvaluateSingleTrajectory(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::vector<const Obstacle*>& obstacles,
    const EudmScenario* const scenario, const std::string& last_best_lane_id,
    double best_eudm_cost, double target_speed,
    const DiscretizedTrajectory* prev_trajectory,
    bool is_lane_cruise,
    EvaluatorCandidate* const candidate) {
  const auto& candi_ref_line_info =
      frame->FindReferenceLineInfoById(candidate->lane_id);

  double safety_cost =
      ComputeSafetyCost(candidate->states, obstacles, scenario,
                        candi_ref_line_info.get()) *
      weights_.safety();

  double progress_cost =
      ComputeProgressCost(candidate->states, target_speed) * weights_.progress();

  double comfort_cost = ComputeComfortCost(candidate->controls);

  double lat_consistency_cost =
      ComputeLateralConsistencyCost(candidate->states, prev_trajectory) *
      weights_.lateral_consistency();

  // double consistency_cost =
  //     ComputeConsistencyCost(frame, candidate->lane_id, last_best_lane_id) *
  //         weights_.consistency() +
  //     lat_consistency_cost;

  double eudm_cost =
      ComputeEudmPreferenceCost(candidate->eudm_cost, best_eudm_cost) *
      weights_.eudm_preference();

  // double reference_cost =
  //     ComputeReferenceCost(frame, candidate->lane_id, reference_line_info) *
  //     weights_.reference_deviation();

  // double traj_deviation_cost =
  //     ComputeTrajectoryDeviationCost(frame, candidate->lane_id, lateral) *
  //     weights_.traj_deviation();

  double platoon_follow_cost =
      ComputePlatoonFollowCost(frame, candidate->states, is_lane_cruise) *
      weights_.platoon_follow();

  // double illegal_lane_change_cost =
  //     ComputeIllegalLaneChangeCost(frame, candidate->lane_id,
  //                                  frame->GetCurrentReferenceLineInfo()) *
  //     weights_.illegal_lane_change();

  // 同车道两类候选种子速度略有差异时 Progress 即可互相反超，导致在两条线间切换
  double leave_leader_cost =
      LeaveLeaderCost(frame, candidate->lane_id, last_best_lane_id,
                      is_lane_cruise);

  double total_cost = safety_cost + progress_cost + comfort_cost + eudm_cost +
                      platoon_follow_cost + lat_consistency_cost +
                      leave_leader_cost;

  candidate->cost = total_cost;

  std::stringstream cost_debug;
  cost_debug << std::fixed << std::setprecision(1)
             << "lane_id: " << candidate->lane_id
             << ", Total cost: " << total_cost << ", Safety: " << safety_cost
             << ", Progress: " << progress_cost << ", Comfort: " << comfort_cost
            //  << ", Consistency: " << consistency_cost
            //  << " (lat " << lat_consistency_cost << ")"
            //  << ", Reference: " << reference_cost
            //  << ", TrajDeviation: " << traj_deviation_cost
             << ", PlatoonFollow: " << platoon_follow_cost
             << ", LatConsist: " << lat_consistency_cost
            //  << ", Illegal LC: " << illegal_lane_change_cost
             << ", Eudm: " << eudm_cost
             << ", LeaveLeader: " << leave_leader_cost;
  ADEBUG << cost_debug.str();

  return total_cost;
}

const EudmTrajectory* TrajectoryEvaluator::FindPrediction(
    const EudmScenario* const scenario, const Obstacle* const obs) const {
  double t0 = 0.0;
  if (obs == nullptr || obs->is_occ() || !EudmTimeOrigin(scenario, &t0)) {
    return nullptr;
  }
  // 只要求覆盖到远端截断点：之后的采样全部复用截断处的位姿。
  const double t_end = t0 + static_cast<int>(task_config_.horizon() * 0.7) *
                                task_config_.time_step();
  return FindEudmTrajectory(scenario, obs->id(), t_end);
}

std::vector<const EudmTrajectory*> TrajectoryEvaluator::ResolvePredictions(
    const std::vector<const Obstacle*>& obstacles,
    const EudmScenario* const scenario) const {
  std::vector<const EudmTrajectory*> trajs(obstacles.size(), nullptr);
  for (size_t j = 0; j < obstacles.size(); ++j) {
    trajs[j] = FindPrediction(scenario, obstacles[j]);
  }
  return trajs;
}

pnc::PathPoint TrajectoryEvaluator::ObstaclePointAt(
    const Obstacle* const obs, const EudmTrajectory* const traj,
    const double eudm_t0, const int step, const double time) const {
  if (traj != nullptr) {
    const int k = std::min(
        step, static_cast<int>(task_config_.horizon() * 0.7));
    State s;
    if (InterpolateEudmState(*traj, eudm_t0 + k * task_config_.time_step(),
                             &s)) {
      pnc::PathPoint pt;
      pt.set_x(s(0));
      pt.set_y(s(1));
      pt.set_theta(s(2));
      return pt;
    }
  }
  return obs->GetPointAtTime(time).path_point();
}

pnc::Box2d TrajectoryEvaluator::ObstacleBoxAt(const Obstacle* const obs,
                                              const EudmTrajectory* const traj,
                                              const double eudm_t0,
                                              const int step,
                                              const double time) const {
  // 复用 Obstacle::GetBoundingBox，中心/朝向/长宽口径与原始预测路径一致。
  return obs->GetBoundingBox(ObstaclePointAt(obs, traj, eudm_t0, step, time));
}

bool TrajectoryEvaluator::CheckCollision(
    const std::vector<State>& states,
    const std::vector<const Obstacle*>& obstacles,
    const EudmScenario* const scenario) {
  if (obstacles.empty()) {
    return false;
  }
  double eudm_t0 = 0.0;
  EudmTimeOrigin(scenario, &eudm_t0);
  const std::vector<const EudmTrajectory*> eudm_trajs =
      ResolvePredictions(obstacles, scenario);
  constexpr double kLengthBuffer = 0.0;
  constexpr double kWidthBuffer = 0.0;
  for (int i = 0; i < states.size(); ++i) {
    double time = i * task_config_.time_step();
    if (time > task_config_.horizon() * task_config_.time_step() * 0.7) {
      // trick for prediction uncertainty
      break;
    }
    double x = states[i](0);
    double y = states[i](1);
    double theta = states[i](2);
    // Construct ego box
    pnc::Box2d ego_box({x, y}, theta, truck_length_ + kLengthBuffer,
                       truck_width_ + kWidthBuffer);

    for (size_t j = 0; j < obstacles.size(); ++j) {
      const auto* obstacle = obstacles[j];
      if (obstacle->is_virtual()) {
        continue;
      }
      pnc::Box2d obst_box =
          ObstacleBoxAt(obstacle, eudm_trajs[j], eudm_t0, i, time);
      if (obst_box.IsOverlap(ego_box)) {
        ADEBUG << "Collision detected at time " << time
               << ", obst id: " << obstacle->id();
        ADEBUG << "Ego box: center(" << ego_box.center().x() << ", "
               << ego_box.center().y() << "), corners: ";
        for (const auto& corner : ego_box.corners()) {
          ADEBUG << "(" << corner.x() << ", " << corner.y() << ")";
        }
        ADEBUG << "Obstacle box: center(" << obst_box.center().x() << ", "
               << obst_box.center().y() << "), corners: ";
        for (const auto& corner : obst_box.corners()) {
          ADEBUG << "(" << corner.x() << ", " << corner.y() << ")";
        }
        return true;
      }
    }
  }
  return false;
}

bool TrajectoryEvaluator::CheckTrajectoryValid(
    const std::vector<State>& states, const ReferenceLine* const ref_line) {
  if (states.empty()) {
    return false;
  }

  constexpr double kMaxHeadingDelta = M_PI / 4.0;
  constexpr double kRearFacingLimit = 3.0 * M_PI / 4.0;
  constexpr double kMinSpeed = -1.0;

  // 朝后相对道路方向判断，按起点航向判掉头时会误判；带 hint 沿弧长投影，避免 U 形
  // 路段投到另一侧。
  double ref_heading = pnc::NormalizeAngle(states.front()(2));
  double s_hint = 0.0;
  bool has_hint = false;
  for (size_t i = 0; i < states.size(); ++i) {
    const double theta = pnc::NormalizeAngle(states[i](2));
    if (ref_line != nullptr) {
      const pnc::Vec2d xy(states[i](0), states[i](1));
      pnc::SLPoint sl;
      const bool ok = has_hint ? ref_line->XYToSLWithHint(xy, s_hint, &sl)
                               : ref_line->XYToSL(xy, &sl);
      if (ok) {
        s_hint = sl.s();
        has_hint = true;
        ref_heading = ref_line->GetReferencePoint(sl.s()).theta();
      }
    }
    if (std::abs(pnc::AngleDiff(ref_heading, theta)) > kRearFacingLimit) {
      ADEBUG << "Trajectory invalid due to rear-facing at index " << i
             << ", heading: " << theta << ", ref_heading: " << ref_heading;
      return false;
    }

    const double v = states[i](3);
    if (v < kMinSpeed) {
      ADEBUG << "Trajectory invalid due to negative speed at index " << i
             << ", speed: " << v;
      return false;
    }

    if (i == 0) {
      continue;
    }

    const double prev_theta = pnc::NormalizeAngle(states[i - 1](2));
    if (std::abs(pnc::AngleDiff(prev_theta, theta)) > kMaxHeadingDelta) {
      ADEBUG << "Trajectory invalid due to large heading change at index " << i
             << ", heading: " << theta << ", prev_heading: " << prev_theta;
      return false;
    }

    const double dx = states[i](0) - states[i - 1](0);
    const double dy = states[i](1) - states[i - 1](1);
    const double heading_x = std::cos(theta);
    const double heading_y = std::sin(theta);
    const double forward_proj = dx * heading_x + dy * heading_y;
    if (forward_proj < -0.05) {
      ADEBUG << "Trajectory invalid due to backward movement at index " << i
             << ", forward_proj: " << forward_proj;
      return false;
    }
  }

  return true;
}

std::vector<const Obstacle*> TrajectoryEvaluator::FilterObstacles(
    Frame* const frame, const std::vector<const Obstacle*>& obstacles,
    const EudmScenario* const scenario) {
  std::vector<const Obstacle*> filtered_obstacles;
  const auto& cur_ref_line_info = frame->GetCurrentReferenceLineInfo();
  if (cur_ref_line_info != nullptr) {
    for (const auto* obs : obstacles) {
      if (obs == nullptr) {
        continue;
      }
      auto obstacle_on_cur_lane = cur_ref_line_info->path_decision()->Find(obs->id());
      if (obstacle_on_cur_lane == nullptr) {
        // ADEBUG << "Cannot find Obstacle [" << obs->id()
        //        << "on current lane, keep in evaluation";
        filtered_obstacles.push_back(obs);
        continue;
      }

      // trick for prediction uncertainty
      SLBoundary sl_boundary = obstacle_on_cur_lane->sl_boundary();
      // ADEBUG << "Obstacle [" << obs->id() << "], end_s: " << sl_boundary.end_s()
      //        << ", tractor start_s: "
      //        << cur_ref_line_info->tractor_sl_boundary().start_s()
      //        << ", is_completely_inside_lane: "
      //        << cur_ref_line_info->reference_line().IsCompletelyInsideLane(
      //               sl_boundary, 0.8);
      bool is_in_current_lane =
          cur_ref_line_info->reference_line().IsCompletelyInsideLane(sl_boundary,
                                                                     0.8);
      // 后方障碍物仅在有 EUDM 交互推演时参与评价，原始预测不考虑自车，会评出虚假
      // 碰撞。
      const bool has_eudm_pred = FindPrediction(scenario, obs) != nullptr;
      if (is_in_current_lane) {
        if (!has_eudm_pred &&
            sl_boundary.end_s() <
            cur_ref_line_info->tractor_sl_boundary().start_s()) {
          // ADEBUG << "Obstacle[" << obs->id()
          //        << "] is behind ego, skip in evaluation";
          continue;
        }
      } else {
        // if (sl_boundary.end_s() <
        //     cur_ref_line_info->tractor_sl_boundary().start_s() - 40.0) {
        //   // ADEBUG << "Obstacle[" << obs->id()
        //   //        << "] is behind ego, skip in evaluation";
        //   continue;
        // }
        if (!has_eudm_pred &&
            sl_boundary.start_s() <
            cur_ref_line_info->tractor_sl_boundary().start_s()) {
          // ADEBUG << "Obstacle[" << obs->id()
          //        << "] is behind ego, skip in evaluation";
          continue;
        }
        if (obs->perception_obstacle().type() ==
                pnc::PerceptionObstacle::VEHICLE &&
            obs->perception_obstacle().width() < 1.0 &&
            obs->perception_obstacle().length() < 1.0) {
          if (sl_boundary.end_s() <
              cur_ref_line_info->tractor_sl_boundary().start_s()) {
            // ADEBUG << "Vehicle Obstacle[" << obs->id()
            //        << "] is far behind ego, skip in evaluation";
            continue;
          }
        }
      }

      if ((cur_ref_line_info->tractor_sl_boundary().start_l() - sl_boundary.end_l() > 4.0 ||
          sl_boundary.start_l() - cur_ref_line_info->tractor_sl_boundary().end_l() > 4.0) && 
          !is_in_current_lane) {
        // ADEBUG << "obstacle[" << obs->id() << "] is far from ego laterally,
        // skip";
        continue;
      }
      if (!obs->is_static() &&
          sl_boundary.end_s() <
              cur_ref_line_info->tractor_sl_boundary().end_s() &&
          (cur_ref_line_info->tractor_sl_boundary().start_l() -
                   sl_boundary.end_l() >
               2.0 ||
           sl_boundary.start_l() -
                   cur_ref_line_info->tractor_sl_boundary().end_l() >
               2.0)) {
        continue;
      }

      // oncoming obst
      if (obs->speed() * cos(obs->perception_obstacle().heading()) < -1.0) {
        if (obs->perception_obstacle().type() ==
                pnc::PerceptionObstacle::VEHICLE &&
            obs->perception_obstacle().position().x() >=
                FLAGS_longitudinal_range_oncoming_vehicle) {
          ADEBUG << "obstacle is oncoming vehicle, x: "
                 << obs->perception_obstacle().position().x();
          continue;
        } else if (obs->perception_obstacle().type() ==
                       pnc::PerceptionObstacle::BICYCLE &&
                   obs->perception_obstacle().position().x() >=
                       (FLAGS_longitudinal_range_oncoming_vehicle / 2)) {
          ADEBUG << "obstacle is oncoming bicycle, x: "
                 << obs->perception_obstacle().position().x();
          continue;
        }
      }

      filtered_obstacles.push_back(obs);
    }
  } else {
    filtered_obstacles = obstacles;
  }
  return filtered_obstacles;
}

double TrajectoryEvaluator::ComputeSafetyCost(
    const std::vector<State>& states,
    const std::vector<const Obstacle*>& obstacles,
    const EudmScenario* const scenario,
    const ReferenceLineInfo* const ref_line_info) {
  double cost = 0.0;
  double lon_thres = weights_.lon_safe_distance_thres();
  double lat_thres = weights_.lat_safe_distance_thres();
  lon_thres = std::max(lon_thres, 1e-6);
  lat_thres = std::max(lat_thres, 1e-6);

  double eudm_t0 = 0.0;
  EudmTimeOrigin(scenario, &eudm_t0);
  const std::vector<const EudmTrajectory*> eudm_trajs =
      ResolvePredictions(obstacles, scenario);
  // 预测只算前一段，后方或横向较远的目标更短，与约束口径一致
  const auto& cc = task_config_.constraint_config();
  std::vector<double> t_last(obstacles.size(), cc.normal_pred_time());
  if (ref_line_info != nullptr && !states.empty()) {
    for (size_t j = 0; j < obstacles.size(); ++j) {
      const Obstacle* const on_ref =
          ref_line_info->path_decision().Find(obstacles[j]->id());
      if (on_ref != nullptr &&
          ObstacleSelector::UseShortPrediction(*ref_line_info, *on_ref,
                                               states.front())) {
        t_last[j] = cc.rear_far_pred_time();
      }
    }
  }
  const double t_max =
      std::max(cc.normal_pred_time(), cc.rear_far_pred_time());

  for (int i = 0; i < states.size(); ++i) {
    double time = i * task_config_.time_step();
    if (time > t_max + 1e-6) {
      break;
    }
    double x = states[i](0);
    double y = states[i](1);
    double theta = states[i](2);
    // 状态点在牵引车后轴，构造牵引车包围盒需前移到几何中心
    const double cx = x + rear_axle_to_center_ * std::cos(theta);
    const double cy = y + rear_axle_to_center_ * std::sin(theta);
    pnc::Box2d ego_box({cx, cy}, theta, truck_length_, truck_width_);
    
    int power = i / 10;
    double discount = std::pow(weights_.discount_factor(), power);

    for (size_t j = 0; j < obstacles.size(); ++j) {
      const auto* obstacle = obstacles[j];
      if (obstacle->is_occ() || time > t_last[j] + 1e-6) {
        continue;
      }
      const pnc::PathPoint obst_pt =
          ObstaclePointAt(obstacle, eudm_trajs[j], eudm_t0, i, time);
      double lon_distance, lat_distance;
      if (obstacle->use_polygon_geometry()) {
        pnc::Box2d::ComputeLonLatGap(ego_box,
                                     obstacle->GetPolygon(obst_pt).corners(),
                                     &lon_distance, &lat_distance);
      } else {
        pnc::Box2d::ComputeLonLatGap(ego_box,
                                     obstacle->GetBoundingBox(obst_pt),
                                     &lon_distance, &lat_distance);
      }
      if (lon_distance < lon_thres && lat_distance < lat_thres) {
        cost += ((lon_thres - lon_distance) / lon_thres) * 
                ((lat_thres - lat_distance) / lat_thres) * discount;
      }
    }
  }
  return cost;
}

double TrajectoryEvaluator::ComputeProgressCost(
    const std::vector<State>& states,
    double target_speed) {
  double cost = 0.0;
  if (states.empty()) return 0.0;

  // 1. Distance traveled (maximize -> negative cost)
  double dist = 0.0;
  if (states.size() > 1) {
    double dx = states.back()(0) - states.front()(0);
    double dy = states.back()(1) - states.front()(1);
    dist = std::hypot(dx, dy);
  }
  cost -= dist;

  // 2. Deviation from target speed
  double speed_cost = 0.0;
  int states_size = static_cast<int>(states.size());
  for (int i = 0; i < states_size; ++i) {
    double v = states[i](3);

    int power = (states_size - i) / 10;
    double discount = std::pow(weights_.discount_factor(), power);
    speed_cost += std::pow(v - target_speed, 2) * discount;
  }
  if (!states.empty()) {
    speed_cost /= static_cast<double>(states.size());
  }
  cost += speed_cost * weights_.ref_vel();

  return cost;
}

double TrajectoryEvaluator::ComputeComfortCost(
    const std::vector<Control>& controls) {
  double cost = 0.0;
  for (size_t i = 0; i < controls.size(); ++i) {
    int power = static_cast<int>(i / 10);
    double discount = std::pow(weights_.discount_factor(), power);

    double acc = controls[i](0);
    double steer = controls[i](1);
    
    cost += std::pow(acc, 2) * weights_.acc() * discount;
    cost += std::pow(steer, 2) * weights_.steer() * discount;

    if (i > 0) {
      double jerk_lon = (acc - controls[i-1](0)) / task_config_.time_step(); 
      double jerk_lat = (steer - controls[i-1](1)) / task_config_.time_step();
      cost += std::pow(jerk_lon, 2) * weights_.jerk_lon() * discount;
      cost += std::pow(jerk_lat, 2) * weights_.jerk_lat() * discount;
    }
  }
  return cost;
}

bool TrajectoryEvaluator::HasValidLaneOrder(const ReferenceLine& ref_line) {
  return ref_line.platoon_property().type ==
         PlatooningRefLineProperty::Type::LANE_CENTER_LINE;
}

double TrajectoryEvaluator::ComputeConsistencyCost(
    Frame* const frame, const std::string& candi_lane_id,
    const std::string& last_best_lane_id) {
  if (last_best_lane_id.empty()) {
    return 0.0;
  }

  const auto& candi_ref_line_info =
      frame->FindReferenceLineInfoById(candi_lane_id);
  const auto& last_ref_line_info =
      frame->FindReferenceLineInfoById(last_best_lane_id);

  if (candi_ref_line_info == nullptr || last_ref_line_info == nullptr) {
    return 0.0;
  }

  // ADEBUG << "candi_lane_id: " << candi_lane_id
  //        << ", last_best_lane_id: " << last_best_lane_id;

  if (!HasValidLaneOrder(candi_ref_line_info->reference_line())) {
    return 0.0;
  }

  pnc::LaneOrder candi_lane_order =
      candi_ref_line_info->reference_line().lane_order();

  int order_diff_to_last = 0;
  if (HasValidLaneOrder(last_ref_line_info->reference_line())) {
    order_diff_to_last =
        std::abs(static_cast<int>(candi_lane_order) -
                 static_cast<int>(last_ref_line_info->reference_line()
                                      .lane_order()));
  }

  double cost = static_cast<double>(order_diff_to_last) * 0.5;

  const auto& cur_ref_line_info = frame->GetCurrentReferenceLineInfo();
  if (cur_ref_line_info == nullptr ||
      !HasValidLaneOrder(cur_ref_line_info->reference_line())) {
    return cost;
  }

  pnc::LaneOrder cur_lane_order =
      cur_ref_line_info->reference_line().lane_order();
  int order_diff_to_cur = std::abs(static_cast<int>(candi_lane_order) -
                                   static_cast<int>(cur_lane_order));

  double consistancy_factor = 1.0;
  const double stop_line_distance =
      std::fabs(frame->nearest_stop_line_distance());
  ADEBUG << "Stop line distance: " << stop_line_distance;
  const double kStopLineDistanceThreshold = 150.0;
  if (stop_line_distance < kStopLineDistanceThreshold &&
      !candi_ref_line_info->reference_line().is_right_turn_lane()) {
    consistancy_factor =
        1.0 + (kStopLineDistanceThreshold - stop_line_distance) * 15.0 /
                  kStopLineDistanceThreshold;
  }

  cost += static_cast<double>(order_diff_to_cur) * consistancy_factor;
  ADEBUG << "Consistency cost: " << cost << ", candi: [" << candi_lane_id
         << "], last_best: [" << last_best_lane_id
         << "], order_diff_to_last: " << order_diff_to_last
         << ", order_diff_to_cur: " << order_diff_to_cur
         << ", consistancy_factor: " << consistancy_factor;

  return cost;
}

double TrajectoryEvaluator::ComputeReferenceCost(
    Frame* const frame, const std::string& candi_lane_id,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  if (reference_line_info == nullptr) {
    return 0.0;
  }
  const auto& candi_ref_line_info =
      frame->FindReferenceLineInfoById(candi_lane_id);
  if (candi_ref_line_info == nullptr) {
    return 0.0;
  }
  double reference_cost = 0.0;

  if (candi_ref_line_info->reference_line().is_right_turn_lane() &&
      reference_line_info->reference_line().is_death_lane().first) {
    ADEBUG << "Candidate lane is right turn lane, reference lane is death "
              "lane. No reference cost.";
    return 0.0;
  }

  int candi_order =
      static_cast<int>(candi_ref_line_info->reference_line().lane_order());
  int ref_order =
      static_cast<int>(reference_line_info->reference_line().lane_order());
  reference_cost += std::abs(candi_order - ref_order);

  constexpr double death_lane_length_threshold = 200.0;
  const double death_lane_length =
      candi_ref_line_info->reference_line().is_death_lane().second;
  if (candi_ref_line_info->reference_line().is_death_lane().first &&
      death_lane_length < death_lane_length_threshold && candi_order != ref_order) {
    reference_cost +=
        std::pow((death_lane_length_threshold - death_lane_length) / 10.0, 2.0);
  }

  // ADEBUG << "Reference cost, candi_lane_id: " << candi_lane_id
  //        << ", is_death_lane: "
  //        << candi_ref_line_info->reference_line().is_death_lane().first
  //        << ", death_lane_length: "
  //        << candi_ref_line_info->reference_line().is_death_lane().second
  //        << ", order_diff: " << std::abs(candi_order - ref_order)
  //        << ", reference_cost: " << reference_cost;
  return reference_cost;
}

std::vector<double> TrajectoryEvaluator::LateralProfile(
    const ReferenceLine& ref_line, const std::vector<State>& states) {
  std::vector<double> lateral(states.size(),
                              std::numeric_limits<double>::quiet_NaN());
  for (size_t i = 0; i < states.size(); ++i) {
    pnc::SLPoint sl_point;
    if (ref_line.XYToSL(pnc::Vec2d(states[i](0), states[i](1)), &sl_point)) {
      lateral[i] = sl_point.l();
    }
  }
  return lateral;
}

double TrajectoryEvaluator::ComputeLateralConsistencyCost(
    const std::vector<State>& states,
    const DiscretizedTrajectory* prev_trajectory) {
  // 死区忽略正常帧间抖动；上限使该项只作切换门槛，不阻止真正的决策变化
  constexpr double kDeadZone = 0.2;  // m
  constexpr double kMaxDev = 1.0;    // m
  if (prev_trajectory == nullptr || prev_trajectory->size() < 2) {
    return 0.0;
  }
  const auto& prev = *prev_trajectory;
  // 两条轨迹都朝前走，线段下标单调推进；只量上一帧轨迹覆盖到的那段。
  double max_dev = 0.0;
  size_t seg = 0;
  for (const auto& state : states) {
    double dev = 0.0;
    while (seg + 1 < prev.size()) {
      const auto& a = prev[seg].path_point();
      const auto& b = prev[seg + 1].path_point();
      const Position ab(b.x() - a.x(), b.y() - a.y());
      const Position ap(state(0) - a.x(), state(1) - a.y());
      const double len_sq = ab.squaredNorm();
      const double t = len_sq > 1e-6 ? ap.dot(ab) / len_sq : 2.0;
      if (t > 1.0) {
        ++seg;
        continue;
      }
      // 落在上一帧轨迹起点之前的不算
      if (t >= 0.0 || seg > 0) {
        dev = (ap - pnc::Clamp(t, 0.0, 1.0) * ab).norm();
      }
      break;
    }
    if (seg + 1 >= prev.size()) {
      break;
    }
    max_dev = std::max(max_dev, dev);
  }
  return pnc::Clamp(max_dev - kDeadZone, 0.0, kMaxDev - kDeadZone);
}

double TrajectoryEvaluator::ComputeEudmPreferenceCost(double eudm_cost,
                                                      double best_eudm_cost) {
  if (best_eudm_cost >= std::numeric_limits<double>::max()) {
    return 0.0;
  }
  // At 30 (x3 = 90) a lane-change future that yields lost to lane keeping on
  // Progress alone, cancelling a lane change half done (L4-45312).
  constexpr double kMaxDelta = 60.0;
  return pnc::Clamp(eudm_cost - best_eudm_cost, 0.0, kMaxDelta);
}

double TrajectoryEvaluator::ComputeTrajectoryDeviationCost(
    Frame* const frame, const std::string& candi_lane_id,
    const std::vector<double>& lateral) {
  if (lateral.empty()) {
    return 0.0;
  }
  const auto& candi_ref_line_info =
      frame->FindReferenceLineInfoById(candi_lane_id);
  if (candi_ref_line_info == nullptr) {
    return 0.0;
  }

  const auto& ref_line = candi_ref_line_info->reference_line();
  const auto line_type = ref_line.platoon_property().type;
  const bool follow_leader =
      line_type ==
          PlatooningRefLineProperty::Type::LEADING_VEHICLE_CRUISE_PATH ||
      line_type ==
          PlatooningRefLineProperty::Type::LEADING_VEHICLE_LANE_CHANGE_PATH;
  constexpr double kDeadZone = 0.3;
  constexpr double kMaxErr = 2.0;

  double cost = 0.0;
  int valid_count = 0;

  int states_size = static_cast<int>(lateral.size());
  for (int i = 0; i < states_size; ++i) {
    if (std::isnan(lateral[i])) {
      continue;
    }
    if (follow_leader) {
      const double e = pnc::Clamp(std::abs(lateral[i]) - kDeadZone, 0.0, kMaxErr);
      cost += e * e;
    } else {
      // 折扣近期点：i越小（越靠前），power越大，权重越低
      // 强调远期点：变道场景只需轨迹末端贴近目标车道中心
      int power = (states_size - i) / 10;
      double discount = std::pow(weights_.discount_factor(), power);
      cost += std::pow(lateral[i], 2) * discount;
    }
    ++valid_count;
  }

  if (valid_count > 0) {
    cost /= static_cast<double>(valid_count);
  }

  // ADEBUG << "TrajDeviation cost (raw): " << cost
  //        << ", candi_lane_id: " << candi_lane_id
  //        << ", valid_count: " << valid_count;
  return cost;
}

bool TrajectoryEvaluator::FollowingLeaderInLane(Frame* const frame) {
  const auto* lead = LeadVehicle::Instance();
  return frame != nullptr &&
         frame->GetPlatoonLeaderReferenceLineInfo() != nullptr &&
         lead != nullptr && lead->is_valided() && !lead->is_lane_change() &&
         !frame->ego_lane_id().empty() &&
         lead->lane_id() == frame->ego_lane_id();
}

double TrajectoryEvaluator::LeaveLeaderCost(
    Frame* const frame, const std::string& candi_lane_id,
    const std::string& last_best_lane_id, bool is_lane_cruise) {
  // 约为同车道两类候选 Progress 的典型差值
  constexpr double kMargin = 60.0;
  // Lane cruise: the platoon-follow stickiness is decided by EUDM (LK-priority cost
  // shaping) and passed down via ComputeEudmPreferenceCost; this hard margin would
  // also block switching back to the lane-center candidate after a follow lane change.
  if (is_lane_cruise) {
    return 0.0;
  }
  if (!FollowingLeaderInLane(frame)) {
    return 0.0;
  }
  const std::string leader_id =
      frame->GetPlatoonLeaderReferenceLineInfo()->path_id();
  return last_best_lane_id == leader_id && candi_lane_id != leader_id
             ? kMargin
             : 0.0;
}

bool TrajectoryEvaluator::OnLeaderPath(
    Frame* const frame, const std::vector<EvaluatorCandidate>& candidates) {
  const auto* lead = LeadVehicle::Instance();
  const auto leader_info =
      frame == nullptr ? nullptr : frame->GetPlatoonLeaderReferenceLineInfo();
  if (leader_info == nullptr || lead == nullptr || !lead->is_valided() ||
      lead->is_lane_change() || candidates.empty() ||
      candidates.front().states.empty()) {
    return false;
  }
  // 起点离领航车线不超过此值即在领航车路径上，与编队跟随代价同一门槛
  constexpr double kOnPathL = 1.5;  // m
  // 各候选起点相同
  const State& start = candidates.front().states.front();
  pnc::SLPoint sl;
  return leader_info->reference_line().XYToSL(pnc::Vec2d(start(0), start(1)),
                                              &sl) &&
         std::abs(sl.l()) <= kOnPathL;
}

bool TrajectoryEvaluator::LeavesLeader(Frame* const frame,
                                       const std::string& candi_lane_id) {
  return candi_lane_id !=
             frame->GetPlatoonLeaderReferenceLineInfo()->path_id() &&
         candi_lane_id != LeadVehicle::Instance()->lane_id();
}

double TrajectoryEvaluator::ComputePlatoonFollowCost(
    Frame* const frame, const std::vector<State>& states, bool is_lane_cruise) {
  // Lane cruise: the platoon obligation to hug the leader's history path is dropped; the
  // default behavior is lane center keeping and the leader is only a dynamic front vehicle.
  if (is_lane_cruise) {
    return 0.0;
  }
  const auto& leader_ref_line_info = frame->GetPlatoonLeaderReferenceLineInfo();
  if (leader_ref_line_info == nullptr || states.empty()) {
    return 0.0;
  }

  const std::vector<double> lateral =
      LateralProfile(leader_ref_line_info->reference_line(), states);

  constexpr double kOffPathL = 1.5;
  if (std::isnan(lateral[0]) || std::abs(lateral[0]) > kOffPathL) {
    return 0.0;
  }

  // 死区忽略车道保持的正常抖动；上限留足一个车道宽，领航车变道时仍有梯度
  constexpr double kDeadZone = 0.3;
  constexpr double kMaxErr = 3.0;

  double cost = 0.0;
  double weight_sum = 0.0;
  const int states_size = static_cast<int>(lateral.size());
  for (int i = 0; i < states_size; ++i) {
    if (std::isnan(lateral[i])) {
      continue;
    }
    // 近端权重小、远端权重大，折扣写法与变道贴线代价一致。
    const double weight =
        std::pow(weights_.discount_factor(), (states_size - i) / 10);
    const double e =
        pnc::Clamp(std::abs(lateral[i]) - kDeadZone, 0.0, kMaxErr);
    cost += e * e * weight;
    weight_sum += weight;
  }
  // 除权重和而不是点数，代价值不随 horizon 和 discount_factor 漂移。
  return weight_sum > 0.0 ? cost / weight_sum : 0.0;
}

double TrajectoryEvaluator::ComputeIllegalLaneChangeCost(
    Frame* const frame, const std::string& candi_lane_id,
    std::shared_ptr<ReferenceLineInfo> const cur_reference_line_info) {
  if (cur_reference_line_info == nullptr) {
    return 0.0;
  }
  const auto& candi_ref_line_info =
      frame->FindReferenceLineInfoById(candi_lane_id);
  if (candi_ref_line_info == nullptr) {
    return 0.0;
  }

  double illegal_lane_change_cost = 0.0;

  pnc::LaneMarkingType left_lane_marker, right_lane_marker;
  double ego_s = cur_reference_line_info->tractor_sl_boundary().end_s();
  cur_reference_line_info->reference_line().GetLaneMarkingType(
      ego_s, &left_lane_marker, &right_lane_marker);

  auto left_ref_line_info = frame->GetLeftReferenceLineInfo();
  auto left_left_ref_line_info = frame->GetLeftLeftReferenceLineInfo();
  auto right_ref_line_info = frame->GetRightReferenceLineInfo();
  auto right_right_ref_line_info = frame->GetRightRightReferenceLineInfo();

  if ((left_ref_line_info != nullptr &&
       left_ref_line_info->reference_line().id() == candi_lane_id) ||
      (left_left_ref_line_info != nullptr &&
       left_left_ref_line_info->reference_line().id() == candi_lane_id)) {
    if (left_lane_marker != pnc::LaneMarkingType::LBR_MARKING_NONE &&
        left_lane_marker !=
            pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE &&
        left_lane_marker != pnc::LaneMarkingType::
                                LBR_MARKING_LEFT_SOLID_LINE_RIGHT_DASHED_LINE &&
        left_lane_marker !=
            pnc::LaneMarkingType::
                LBR_MARKING_DOUBLE_WHITE_DOUBLE_YELLOW_DASHED_LINE &&
        left_lane_marker !=
            pnc::LaneMarkingType::LBR_MARKING_DOUBLE_DASHED_LINE) {
      illegal_lane_change_cost += 1.0;
    }
  }
  if ((right_ref_line_info != nullptr &&
       right_ref_line_info->reference_line().id() == candi_lane_id) ||
      (right_right_ref_line_info != nullptr &&
       right_right_ref_line_info->reference_line().id() == candi_lane_id)) {
    if (right_lane_marker != pnc::LaneMarkingType::LBR_MARKING_NONE &&
        right_lane_marker !=
            pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE &&
        right_lane_marker !=
            pnc::LaneMarkingType::
                LBR_MARKING_RIGHT_SOLID_LINE_LEFT_DASHED_LINE &&
        right_lane_marker !=
            pnc::LaneMarkingType::
                LBR_MARKING_DOUBLE_WHITE_DOUBLE_YELLOW_DASHED_LINE &&
        right_lane_marker !=
            pnc::LaneMarkingType::LBR_MARKING_DOUBLE_DASHED_LINE) {
      illegal_lane_change_cost += 1.0;
    }
  }

  if (cur_reference_line_info->reference_line().travel_direction() !=
          pnc::TravelDirection::IN_NEGATIVE_DIRECTION &&
      candi_ref_line_info->reference_line().travel_direction() ==
          pnc::TravelDirection::IN_NEGATIVE_DIRECTION) {
    illegal_lane_change_cost += 3.0;
  } else if (cur_reference_line_info->reference_line().travel_direction() ==
                 pnc::TravelDirection::IN_NEGATIVE_DIRECTION &&
             candi_ref_line_info->reference_line().travel_direction() !=
                 pnc::TravelDirection::IN_NEGATIVE_DIRECTION) {
    illegal_lane_change_cost -= 2.0;
  }

  // ADEBUG << "Illegal lane change cost: " << illegal_lane_change_cost
  //        << ", candi_lane_id: " << candi_lane_id
  //        << ", left_lane_marker: " << static_cast<int>(left_lane_marker)
  //        << ", right_lane_marker: " << static_cast<int>(right_lane_marker);

  return illegal_lane_change_cost;
}

}  // namespace planning
}  // namespace deepway