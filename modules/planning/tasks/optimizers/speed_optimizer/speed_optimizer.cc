/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/speed_optimizer/speed_optimizer.h"

#include <google/protobuf/text_format.h>

#include <ctime>
#include <fstream>
#include <limits>

#include "common/truck_state/truck_state_provider.h"
#include "common/util/truck_helper.h"
#include "common/obstacle/path_decision.h"
#include "common/path/path_data.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/speed/speed_data.h"
#include "common/speed/st_graph_data.h"
#include "common/time/time.h"
#include "tasks/optimizers/speed_optimizer/piecewise_jerk_osqp.h"
#include "tasks/optimizers/speed_optimizer/piecewise_jerk_phralm.h"
#include "platoon/lead_vehicle.h"
#include "platoon/platoon_instruction.h"

namespace deepway {
namespace planning {
constexpr double kMathEpsilon = 1e-5;

// constexpr double kStopBuffer = 10.0;
// constexpr double kYieldBuffer = 1.0;
// constexpr double kFollowBuffer = 10.0;
// constexpr double kOverTakeBuffer = 1.0;

SpeedOptimizer::SpeedOptimizer(
    const pnc::TaskConfig& config,
    const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {}

void SpeedOptimizer::Init(const pnc::TaskConfig& config) {
  config_ = config;
  has_stop_obstacle_ = false;
  return;
}

void SpeedOptimizer::Reset() {
  pre_a_obs_ = 0.0;
}

bool SpeedOptimizer::Process(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    Frame* const frame) {
  Task::Process(reference_line_info, frame);

  if (!config_.speed_optimizer_config().enabled()) {
    AINFO << "Skip task: " << name() << " by config.";
    return true;
  }

  const SpeedData& reference_speed_data = reference_line_info->speed_data();
  SpeedData* speed_data = reference_line_info->mutable_speed_data();
  const PathData& path_data = reference_line_info->path_data();
  if (path_data.planned_path().empty()) {
    AERROR << "Empty path data";
    return false;
  }
  if (reference_speed_data.empty()) {
    AERROR << "Empty speed data";
    return false;
  }
  // ADEBUG << DebugString();
  // ADEBUG << path_data.DebugString();
  // ADEBUG << reference_speed_data.DebugString();

  const StGraphData& st_graph_data = reference_line_info->st_graph_data();
  std::array<double, 3> init_s = {0.0, st_graph_data.init_point().v(),
                                  st_graph_data.init_point().a()};
  if (init_s[1] < 0.0) {
    AWARN << "error: init_v < 0.0";
    init_s[1] = 0.0;
  }
  if (init_s[1] + 0.01 * init_s[2] < 0.0) {
    AWARN << "error: init_a too small ! < 0.0";
    init_s[2] = 0.0;
  }
  ADEBUG << "init state: " << init_s[0] << ", " << init_s[1] << ", "
         << init_s[2];

  constexpr double kDeltaT = 0.1;
  const double total_time = FLAGS_trajectory_time_length;  // 8.0
  const int num_of_knots = static_cast<int>(total_time / kDeltaT) + 1;
  double longitudinal_acc_lower_bound =
      std::fmin(pnc::TruckStateProvider::GetMaxDeceleration(), init_s[2]);
  
  double longitudinal_acc_upper_bound = pnc::TruckStateProvider::GetMaxAcceleration();
  longitudinal_acc_upper_bound = std::fmax(longitudinal_acc_upper_bound, init_s[2]);

  kine_limit_ = KinematicLimit(
      init_s[0], init_s[1], init_s[2], 0.0, 33.0, longitudinal_acc_lower_bound,
      longitudinal_acc_upper_bound, FLAGS_longitudinal_jerk_lower_bound,
      FLAGS_longitudinal_jerk_upper_bound, kDeltaT, total_time);
  lower_kine_state_ = kine_limit_.GetLowerLimit();
  upper_kine_state_ = kine_limit_.GetUpperLimit();
  if (config_.speed_optimizer_config().using_optimization_methods()== 2) {
    piecewise_jerk_speed_optimizer =
        std::make_shared<PiecewiseJerkPhrAlm>(num_of_knots, kDeltaT, init_s, false);
  } else {
    piecewise_jerk_speed_optimizer =
        std::make_shared<PiecewiseJerkOSQP>(num_of_knots, kDeltaT, init_s);
  }

  // weight
  SpeedOptimizerWeights weights;
  weights = config_.speed_optimizer_config().default_weights();
  target_obstacle_ = nullptr;
  stop_obstacle_ = nullptr;
  has_stop_obstacle_ = false;
  if (!reference_line_info_->st_graph_data().st_boundaries().empty()) {
    if (!OptimizationWeightsSchedulerInit()) {
      AERROR << "Init optimizer weights scheduler failed";
    } else {
      weights = LookupOptimizerWights();
      ADEBUG << "update optimization weights";
      if (!target_obstacle_) {
        ADEBUG << "pointer to target obstacle is null";
      }
    }
  }
  // if (has_stop_obstacle_) {
  //   ADEBUG << "Using stop weight";
  //   weights = config_.speed_optimizer_config().stop_weights();
  // }
  piecewise_jerk_speed_optimizer->set_weight(weights);

  if (target_obstacle_) {
    GetTargetObstacleAcc();
  }

  // s bounds
  std::unordered_map<std::string, double> prev_s_map = {};
  for (const auto* st_boundary : st_graph_data.st_boundaries()) {
    prev_s_map[st_boundary->id()] = st_boundary->bottom_left_point().s();
  }

  double max_s = init_s[1] * total_time +
                 0.5 * longitudinal_acc_upper_bound * total_time * total_time;
  PathDecision* path_decision = reference_line_info_->path_decision();
  s_bounds_.clear();
  for (int i = 0; i < num_of_knots; ++i) {
    const double t = i * kDeltaT;
    double s_lower_bound = 0.0;
    double s_upper_bound = max_s;
    const double lon_buffer = 0.5;

    // calculate kine_lower_s
    double kine_lower_s = 0.0;
    if (i >= lower_kine_state_.size()) {
      kine_lower_s = lower_kine_state_.back().s;
    } else {
      kine_lower_s = lower_kine_state_[i].s;
    }

    double v_lower = 0.0;
    if (LeadVehicle::Instance()->is_valided()) {
      const auto obstacle_ptr = LeadVehicle::Instance()->obstacle_ptr();
      const auto& st_boundary = obstacle_ptr->st_boundary();
      const auto& lon_decision = obstacle_ptr->longitudinal_decision();
      // const double lon_buffer = st_boundary.longitudinal_distance_buffer();

      double s_lower = 0.0;
      double s_upper = 0.0;
      if (!st_boundary.GetUnblockSRange(t, s_lower, s_upper, lon_decision)) {
        continue;
      }

      // 领航车的s修正
      double a_obs;
      if (target_obstacle_ && 
          target_obstacle_->is_lead_vehicle() &&
          LeadVehicle::Instance()->is_acc_invalid()) {
        a_obs = target_obstacle_acceleration_;
        if (t >= st_boundary.bottom_left_point().t()) {
          s_upper += 0.5 * a_obs * t * t;
          s_upper = std::max(s_upper, prev_s_map[target_obstacle_->id()]);
          prev_s_map[target_obstacle_->id()] = s_upper;
        }
      } else {
        a_obs = obstacle_ptr->acceleration();
      }

      double v_obs = obstacle_ptr->speed();
      v_lower = v_obs + a_obs * t;
      v_lower = std::max(v_lower, 0.0);
      
      // ADEBUG << "t, v_lower, v_upper: " 
      //        << i * 0.1 << ", " <<  v_lower << ", " << v_upper;

      double safe_distance = FLAGS_longitudinal_safe_distance;
      if (target_obstacle_ != nullptr && target_obstacle_->is_lead_vehicle()) {
        safe_distance = PlatoonInstruction::Instance()->command().min_safe_following_distance();
        // ADEBUG << "platoon-speed_decider and s0: " << safe_distance;
      }

      if (lon_decision.has_stop()) {
        if (obstacle_ptr->is_virtual()) {
          s_upper_bound = std::fmin(s_upper_bound, s_upper - lon_buffer);
        } else {
          if (a_obs <= 0.0) {
            s_upper_bound = std::fmin(s_upper_bound, s_upper - safe_distance);
          } else {
            s_upper_bound = std::fmin(s_upper_bound, s_upper - lon_buffer);
          }
        }
      } else if (lon_decision.has_follow()) {
        s_upper_bound = std::fmin(s_upper_bound, s_upper - lon_buffer);
        if (v_lower <= 1e-3 && t < 1.0) {
          s_upper_bound = std::fmin(s_upper_bound, s_upper - safe_distance);
        }
      } else if (lon_decision.has_overtake() && s_lower > 0.1) {
        s_lower_bound = std::fmax(s_lower_bound + lon_buffer, s_lower);
      } else if (lon_decision.has_yield()) {
        s_upper_bound = std::fmin(s_upper_bound, s_upper - lon_buffer);
      }
      if (kine_lower_s >= s_upper_bound) {
        // ADEBUG << "using kinematic lower s as s_upper";
        s_upper_bound = kine_lower_s + 1.0;
      }
      if (s_lower_bound > s_upper_bound) {
        // AERROR << "s_lower_bound larger than s_upper_bound on STGraph";
        // speed_data->clear();
        // return false;
        s_upper_bound = s_lower_bound + 1.0;
      }
    }

    bool has_stop_obs = false;
    for (const auto* obstacle_ptr : path_decision->obstacles().Items()) {
      if (obstacle_ptr->st_boundary().IsEmpty()) {
        continue;
      }
      const auto& st_boundary = obstacle_ptr->st_boundary();
      const auto& lon_decision = obstacle_ptr->longitudinal_decision();
      // const double lon_buffer = st_boundary.longitudinal_distance_buffer();

      double s_lower = 0.0;
      double s_upper = 0.0;
      if (!st_boundary.GetUnblockSRange(t, s_lower, s_upper, lon_decision)) {
        continue;
      }

      // 目标障碍物的s修正
      double a_obs;
      if (target_obstacle_ && obstacle_ptr->id() == target_obstacle_->id()) {
        a_obs = target_obstacle_acceleration_;
        if (t >= st_boundary.bottom_left_point().t()) {
          s_upper += 0.5 * a_obs * t * t;
          // ADEBUG << "s_upper, prev_s_map: " << s_upper << ", " << prev_s_map[target_obstacle_->id()];
          s_upper = std::max(s_upper, prev_s_map[target_obstacle_->id()]);
          prev_s_map[target_obstacle_->id()] = s_upper;
        }
      } else {
        a_obs = 0.0;
      }

      double v_obs;
      if (FLAGS_use_utm_coordinate) {
        auto localize_pose = pnc::TruckStateProvider::localize_pose();
        double heading_diff = obstacle_ptr->perception_obstacle().heading() - localize_pose.heading;
        v_obs = obstacle_ptr->speed() * std::cos(heading_diff);
      } else {
        pnc::PathPoint proj_pt =
            reference_line_info_->reference_line().GetReferencePoint(
                obstacle_ptr->perception_obstacle().position().x(),
                obstacle_ptr->perception_obstacle().position().y());
        v_obs = obstacle_ptr->perception_obstacle().velocity().x() *
                    std::cos(proj_pt.theta()) +
                obstacle_ptr->perception_obstacle().velocity().y() *
                    std::sin(proj_pt.theta());
        // ADEBUG << "proj_pt.theta: " << proj_pt.theta() * 57.3;
        // ADEBUG << "v, proj_v: " << v_obs << ", " << obstacle_ptr->speed();
      }
      v_lower = v_obs + a_obs * t;
      v_lower = std::max(v_lower, 0.0);
      
      // ADEBUG << "t, v_lower, v_upper: " 
      //        << i * 0.1 << ", " <<  v_lower << ", " << v_upper;

      double safe_distance = FLAGS_longitudinal_safe_distance;

      if (lon_decision.has_stop()) {
        has_stop_obs = true;
        if (obstacle_ptr->is_virtual()) {
          s_upper_bound = std::fmin(s_upper_bound, s_upper - lon_buffer);
        } else {
          if (a_obs <= 0.0) {
            s_upper_bound = std::fmin(s_upper_bound, s_upper - safe_distance);
          } else {
            s_upper_bound = std::fmin(s_upper_bound, s_upper - lon_buffer);
          }
        }
      } else if (lon_decision.has_follow()) {
        s_upper_bound = std::fmin(s_upper_bound, s_upper - lon_buffer);
        if (v_lower <= 1e-3 && t < 1.0) {
          s_upper_bound = std::fmin(s_upper_bound, s_upper - safe_distance);
        }
      } else if (lon_decision.has_overtake() && s_lower > 0.1) {
        s_lower_bound = std::fmax(s_lower_bound + lon_buffer, s_lower);
      } else if (lon_decision.has_yield()) {
        s_upper_bound = std::fmin(s_upper_bound, s_upper - lon_buffer);
      }
      if (kine_lower_s >= s_upper_bound) {
        // ADEBUG << "using kinematic lower s as s_upper";
        s_upper_bound = kine_lower_s + 1.0;
      }
      if (s_lower_bound > s_upper_bound) {
        // AERROR << "s_lower_bound larger than s_upper_bound on STGraph";
        // speed_data->clear();
        // return false;
        s_upper_bound = s_lower_bound + 1.0;
      }
    }

    // ref s check
    if (!reference_line_info_->reference_line().is_death_lane().first &&
        internal_->planning_status().platooning_status().pattern_type() ==
            PatternType::PLATOON &&
        target_obstacle_ != nullptr &&
        (target_obstacle_->is_lead_vehicle() ||
         init_s[1] >= target_obstacle_->speed() ||
         target_obstacle_acceleration_ <= -2.0)) {
      pnc::SpeedPoint speed_point;
      if (!reference_speed_data.EvaluateByTime(t, &speed_point)) {
        AERROR << "EvaluateByTime error, t = " << t;
        return false;
      }
      double s_ref = speed_point.s() + lon_buffer;
      if (!has_stop_obs && v_lower >= 1.0 && s_ref > s_lower_bound) {
        s_upper_bound = std::min(s_ref, s_upper_bound);
      }
    }

    // ADEBUG << "t, s_lower_bound, s_upper_bound: " 
    //        << i * 0.1 << ", " <<  s_lower_bound << ", " << s_upper_bound;
    s_bounds_.emplace_back(s_lower_bound, s_upper_bound);
  }

  piecewise_jerk_speed_optimizer->set_s_bounds(s_bounds_);
  // dds bounds
  piecewise_jerk_speed_optimizer->set_dds_bounds(
      FLAGS_comfortable_longitudinal_acceleration_lower_bound,
      std::min(longitudinal_acc_upper_bound, pnc::TruckStateProvider::GetComfortableAcceleration()));

  // ddds_bounds //jerk
  piecewise_jerk_speed_optimizer->set_ddds_bounds(
      FLAGS_comfortable_longitudinal_jerk_lower_bound,
      FLAGS_comfortable_longitudinal_jerk_upper_bound);

  // slack_bounds
  const double dds_slack_lower_bound =
      longitudinal_acc_lower_bound -
      FLAGS_comfortable_longitudinal_acceleration_lower_bound;
  const double dds_slack_upper_bound = std::fmax(
      0.0, longitudinal_acc_upper_bound -
               pnc::TruckStateProvider::GetComfortableAcceleration());
  const double ddds_slack_lower_bound =
      FLAGS_longitudinal_jerk_lower_bound -
      FLAGS_comfortable_longitudinal_jerk_lower_bound;
  const double ddds_slack_upper_bound =
      FLAGS_longitudinal_jerk_upper_bound -
      FLAGS_comfortable_longitudinal_jerk_upper_bound;
  piecewise_jerk_speed_optimizer->set_dds_slack_bounds(dds_slack_lower_bound,
                                                      dds_slack_upper_bound);
  piecewise_jerk_speed_optimizer->set_ddds_slack_bounds(ddds_slack_lower_bound,
                                                       ddds_slack_upper_bound);
  
  // s_ref   // ds_ref  // kappa_ref  // warm_start_val
  std::vector<double> s_ref(num_of_knots);
  std::vector<double> ds_ref(num_of_knots);
  std::vector<double> kappa_ref(num_of_knots);
  std::vector<double> warm_start_val(5 * num_of_knots - 1, 0.0);

  for (int i = 0; i < num_of_knots; i++) {
    const double t = i * kDeltaT;

    pnc::SpeedPoint speed_point;
    if (!reference_speed_data.EvaluateByTime(t, &speed_point)) {
      AERROR << "EvaluateByTime error, t = " << t;
      return false;
    }

    ds_ref[i] = speed_point.v();
    s_ref[i] = speed_point.s();
    pnc::PathPoint path_point;
    if (!path_data.GetPathPointByS(speed_point.s(), &path_point)) {
      return false;
    }
    kappa_ref[i] = path_point.kappa();

    warm_start_val[i] = speed_point.s();
    warm_start_val[num_of_knots + i] = speed_point.v();
    warm_start_val[2 * num_of_knots + i] = speed_point.a();
  }
  if (!piecewise_jerk_speed_optimizer->set_s_ref(s_ref)) {
    return false;
  }
  if (!piecewise_jerk_speed_optimizer->set_ds_ref(ds_ref)) {
    return false;
  }
  if (!piecewise_jerk_speed_optimizer->set_kappa_ref(kappa_ref)) {
    return false;
  }
  piecewise_jerk_speed_optimizer->set_warm_start_val(warm_start_val);

  // ds_bounds
  // static std::vector<std::pair<double, double>> ds_bounds;
  double max_speed_limit = 120 / 3.6;
  if (frame_->GetCurrentReferenceLineInfo() != nullptr) {
    max_speed_limit = frame_->GetCurrentReferenceLineInfo()->reference_line().max_speed_limit();
  } else {
    max_speed_limit = reference_line_info_->reference_line().max_speed_limit();
  }

  const auto& planned_path = reference_line_info_->path_data().planned_path();
  double max_kappa = 0.0;
  for (size_t i = 0; i < planned_path.size(); ++i) {
    max_kappa = std::max(std::fabs(planned_path.at(i).kappa()), max_kappa);
  }
  ADEBUG << "max_kappa: " << max_kappa;

  ds_bounds_.clear();
  double speed_limit;
  double thw = FLAGS_longitudinal_follow_time_gap;
  double safe_distance = FLAGS_longitudinal_safe_distance;
  if (target_obstacle_ != nullptr && target_obstacle_->is_lead_vehicle()) {
    thw = PlatoonInstruction::Instance()->command().time_headway();
    safe_distance = PlatoonInstruction::Instance()->command().min_safe_following_distance();
    // ADEBUG << "platoon-speed_decider-thw and s0: " << thw << ", " << safe_distance;
  }
  thw = std::max(thw, 0.0);
  double current_min_speed = init_s[1];
  for (int i = 0; i < num_of_knots; i++) {
    if (!st_graph_data.speed_limit().GetSpeedLimitByS(s_ref[i] + ds_ref[i] * thw, &speed_limit)) {
      return false;
    }
    speed_limit = std::fmin(speed_limit, reference_line_info_->cruise_speed());
    double min_speed = MinVelocity(i * 0.1, init_s[1], init_s[2]);
    double v_diff = init_s[1] - speed_limit;
    v_diff = std::max(v_diff, 0.0);
    if (v_diff <= 10 / 3.6 && current_min_speed > speed_limit) {
      // ADEBUG << "less than speed limit";
      double a_factor = i * 0.05;
      a_factor = pnc::Clamp(a_factor, 0.0, 1.0);
      min_speed =
          current_min_speed +
          a_factor *
              FLAGS_comfortable_longitudinal_acceleration_lower_bound_by_speed_limit *
              0.1;
    }
    current_min_speed = min_speed;
    // ADEBUG << "t, speed_limit, min_speed, v_diff: " << i * kDeltaT << ", "
    //        << speed_limit << ", " << min_speed << ", " << v_diff;
    double upper_bound =
        std::fmax(std::fmax(speed_limit, min_speed), 0.0);

    // ref speed check, only in platoon mode
    if (!reference_line_info_->reference_line().is_death_lane().first &&
        internal_->planning_status().platooning_status().pattern_type() ==
            PatternType::PLATOON &&
        target_obstacle_ != nullptr &&
        (target_obstacle_->is_lead_vehicle() ||
         init_s[1] >= target_obstacle_->speed() || 
         target_obstacle_acceleration_ <= -2.0)) {
      const double t = i * kDeltaT;
      pnc::SpeedPoint speed_point;
      if (!reference_speed_data.EvaluateByTime(t, &speed_point)) {
        AERROR << "EvaluateByTime error, t = " << t;
        return false;
      }
      const double lon_v_buffer = 0.1;
      double v_ref = speed_point.v() + lon_v_buffer;
      if (v_ref >= 1.0) {
        upper_bound = std::min(v_ref, upper_bound);
      }
    }

    ds_bounds_.emplace_back(0.0, upper_bound);
  }
  piecewise_jerk_speed_optimizer->set_ds_bounds(ds_bounds_);

  // Add end constraints
  double end_s = 0.0, end_v = 0.0;

  if (false && AddEndConstraints(&end_s, &end_v)) {
    ADEBUG << "Add endpoint constraints, end_s: " << end_s
           << ", end_v: " << end_v;
    piecewise_jerk_speed_optimizer->set_end_constraints(true, end_s, end_v);
    // s_bounds_.back() = std::make_pair(end_s, end_s);
    // ds_bounds_.back() = std::make_pair(end_v, end_v);
  } else {
    piecewise_jerk_speed_optimizer->set_end_constraints(false, end_s, end_v);
  }
  // AERROR << st_graph_data.speed_limit().DebugString();

  if (frame_->planning_start_point().v() <= 10 / 3.6) {
    piecewise_jerk_speed_optimizer->set_terminal_constraints_flag(true);
  } else if (frame_->planning_start_point().v() >= 20 / 3.6) {
    piecewise_jerk_speed_optimizer->set_terminal_constraints_flag(false);
  }

  // dangerous
  double a_obs = 0.0;
  if (target_obstacle_ != nullptr && !target_obstacle_->is_lead_vehicle()) {
    a_obs = target_obstacle_acceleration_;
  } else if (target_obstacle_ != nullptr && target_obstacle_->is_lead_vehicle()) {
    a_obs = target_obstacle_->acceleration();
  }
  double a_delta = a_obs - pre_a_obs_;
  ADEBUG << "a_obs=" << a_obs << ", pre_a_obs=" << pre_a_obs_
         << ", a_delta=" << a_delta;
  pre_a_obs_ = a_obs;
  
  double is_dangerous = false;
  if (target_obstacle_) {
    if (target_obstacle_->is_lead_vehicle()) { // leading vehicle
      const auto& st_boundary = target_obstacle_->st_boundary();
      if (!st_boundary.IsEmpty()) {
        const auto& lon_decision = target_obstacle_->longitudinal_decision();
        if (lon_decision.has_follow() || lon_decision.has_stop()) {
          double v_obs = target_obstacle_->speed();
          double v = frame_->planning_start_point().v();
          double s_obs = st_boundary.bottom_left_point().s();
          double v_approach_positive = std::max(v - v_obs, 0.0); // 10 - 5 = 5
          double obs_time = GetObsTime(target_obstacle_->id());
          double obs_factor = obs_time / 3.0;
          obs_factor = pnc::Clamp(obs_factor, 0.0, 1.0);
          double s_max_approach = std::max(s_obs - safe_distance, 1.0); // 20 - 40 = -20
          if (a_obs <= -0.2 || target_obstacle_acceleration_ <= -0.2) {
            s_max_approach = std::max(s_obs - (safe_distance * 2), 1.0); // 20 - 40 = -20
          }
          double dec_safe = v_approach_positive * v_approach_positive / (-2 * s_max_approach);
          ADEBUG << "v, v_obs, s_obs, safe_distance, v * thw: " 
                << v << ", " << v_obs << ", " << s_obs << ", " << safe_distance << ", " << v * thw;
          ADEBUG << "leading vehicle, dec_safe: " << dec_safe;
          if (dec_safe < -2.0 || a_obs < -2.5) {
            AERROR << "Is dangerous! ++++++++++++++++++++++++++++++++++++++++++++++++";
            is_dangerous = true;
          }
        }
      }
    } else { // em vehicle
      for (const auto* obstacle_ptr : path_decision->obstacles().Items()) {
        if (obstacle_ptr->id() == target_obstacle_->id()) {
          if (obstacle_ptr->is_virtual()) {
            continue;
          }
          const auto& st_boundary = obstacle_ptr->st_boundary();
          if (st_boundary.IsEmpty()) {
            continue;
          }
          const auto& lon_decision = obstacle_ptr->longitudinal_decision();
          if (lon_decision.has_follow() || lon_decision.has_stop()) {
            double v_obs = obstacle_ptr->speed();
            double v = frame_->planning_start_point().v();
            double s_obs = st_boundary.bottom_left_point().s();
            double v_approach_positive = std::max(v - v_obs, 0.0); // 10 - 5 = 5
            double obs_time = GetObsTime(obstacle_ptr->id());
            double obs_factor = obs_time / 3.0;
            obs_factor = pnc::Clamp(obs_factor, 0.0, 1.0);
            double s_max_approach = std::max(s_obs - safe_distance, 0.5); // 20 - 40 = -20
            if (a_obs <= -0.2 || v > v_obs || FLAGS_is_l4_licence_test) {
              s_max_approach = std::max(s_obs - (safe_distance * 2), 0.5); // 20 - 40 = -20
            }
            double dec_safe = v_approach_positive * v_approach_positive / (-2 * s_max_approach);
            ADEBUG << "v, v_obs, s_obs, safe_distance, v * thw: " 
                  << v << ", " << v_obs << ", " << s_obs << ", " << safe_distance << ", " << v * thw;
            ADEBUG << "em vehicle, dec_safe: " << dec_safe;
            if (dec_safe <= -2.0) {
              AERROR << "Is dangerous! ++++++++++++++++++++++++++++++++++++++++++++++++";
              is_dangerous = true;
            }
          }
        }
      }
    }
  }

  if (a_obs < 0 && a_delta < -0.5) {
    is_dangerous = true;
    ADEBUG << "a_delta less than -0.5, dangerous!!!";
  }

  // optimize and get speed data
  std::vector<double> opt_s;
  std::vector<double> opt_ds;
  std::vector<double> opt_dds;
  if (is_dangerous || !piecewise_jerk_speed_optimizer->Optimize(&opt_s, &opt_ds, &opt_dds)) {
    if (is_dangerous) {
      AERROR << "Is dangerous. use speed decider data...";
      return true;
    }
    AERROR << "Optimize of PiecewiseJerkSpeedOptimizer Failed.";
    if (config_.speed_optimizer_config().enbale_log_csv_when_failed()) {
      std::fstream speed_opt_input;
      CreateLogFile(speed_opt_input, "speed_opt_filed_data");
      speed_opt_input << "num_of_knots,init_s,init_v,init_a," << std::endl;
      speed_opt_input << num_of_knots << "," << init_s[0] << "," << init_s[1]
                      << "," << init_s[2] << std::endl;
      speed_opt_input
          << "weight_dds,weight_ddds,"
             "weight_a_c,weight_s_ref,weight_ds_ref,weight_dds_slack,"
             "weight_ddds_slack,"
          << std::endl;
      speed_opt_input << piecewise_jerk_speed_optimizer->weight_dds() << ","
                      << piecewise_jerk_speed_optimizer->weight_ddds() << ","
                      << piecewise_jerk_speed_optimizer->weight_a_c() << ","
                      << piecewise_jerk_speed_optimizer->weight_s_ref() << ","
                      << piecewise_jerk_speed_optimizer->weight_ds_ref() << ","
                      << piecewise_jerk_speed_optimizer->weight_dds_slack()
                      << ","
                      << piecewise_jerk_speed_optimizer->weight_ddds_slack()
                      << std::endl;
      speed_opt_input << "ref_s,ref_v,ref_a,ref_k,s_lb,s_ub,v_lb,v_ub"
                      << std::endl;
      for (int i = 0; i < num_of_knots; i++) {
        speed_opt_input << s_ref[i] << "," << ds_ref[i] << ","
                        << warm_start_val[2 * num_of_knots + i] << ","
                        << kappa_ref[i] << "," << s_bounds_[i].first << ","
                        << s_bounds_[i].second << "," << ds_bounds_[i].first
                        << "," << ds_bounds_[i].second << std::endl;
      }
      speed_opt_input.close();
    }
    // DrawDebugInfo(true);
    if (config_.speed_optimizer_config()
            .enable_use_heuristic_speed_profile_when_failed()) {
      AWARN << "Speed optimizer failed, use speed decider data...";
      return true;
    } else {
      return false;
    }
  }

  double max_deceleration_decider = 0.0;
  double max_deceleration_optimizer = 0.0;
  for (int i = 0; i < num_of_knots; i++) {
    pnc::SpeedPoint speed_point;
    speed_data->EvaluateByTime(i * kDeltaT, &speed_point);
    if (speed_point.a() < 0) {
      max_deceleration_decider =
          std::min(max_deceleration_decider, speed_point.a());
    }
    if (opt_dds[i] < 0) {
      max_deceleration_optimizer =
          std::min(max_deceleration_optimizer, opt_dds[i]);
    }
  }
  ADEBUG << "max_deceleration_decider, max_deceleration_optimizer: "
         << max_deceleration_decider << ", " << max_deceleration_optimizer;

  if (internal_->planning_status().scenario_status().scenario_type() !=
          pnc::ScenarioType::EMERGENCY_PULL_OVER &&
      max_deceleration_optimizer - max_deceleration_decider < -0.1) {
    AERROR << "optimizer less than decider. use speed decider data...";
    return true;
  }
  
  const Obstacle* crossing_obs = FindCrossingObstacleInTurn(frame);
  if (crossing_obs != nullptr) {
    AINFO << "[SpeedOptimizer] Crossing obstacle detected: id=" << crossing_obs->id()
          << ". Use speed decider data.";
    return true;
  }

  speed_data->clear();
  speed_data->AppendSpeedPoint(0.0, opt_s[0], opt_ds[0], opt_dds[0], 0.0);
  for (int i = 1; i < num_of_knots; i++) {
    if (opt_ds[i] <= 0.0) {
      speed_data->AppendSpeedPoint(kDeltaT * i, opt_s[i - 1], 0.0, 0.0, 0.0);
      continue;
    }
    speed_data->AppendSpeedPoint(kDeltaT * i, opt_s[i], opt_ds[i], opt_dds[i],
                                 (opt_dds[i] - opt_dds[i - 1]) / kDeltaT);
  }
  // keep the first jerk = the second
  if (speed_data->size() >= 2) {
    speed_data->front().set_da((*speed_data)[1].da());
  }

  // ADEBUG << speed_data->DebugString();
  reference_line_info->AddCost(
      std::fabs(piecewise_jerk_speed_optimizer->objective_value()));

  // if (piecewise_jerk_speed_optimizer->time_consumed() > 50) {
  //   std::fstream speed_opt_input;
  //   CreateLogFile(speed_opt_input, "speed_opt_filed_data");
  //   speed_opt_input << "num_of_knots,init_s,init_v,init_a, time = "
  //                   << piecewise_jerk_speed_optimizer->time_consumed() << std::endl;
  //   speed_opt_input << num_of_knots << "," << init_s[0] << "," << init_s[1]
  //                   << "," << init_s[2] << std::endl;
  //   speed_opt_input << "weight_dds,weight_ddds,"
  //                      "weight_a_c,weight_s_ref,weight_ds_ref,weight_dds_slack,"
  //                      "weight_ddds_slack,"
  //                   << std::endl;
  //   speed_opt_input << piecewise_jerk_speed_optimizer->weight_dds() << ","
  //                   << piecewise_jerk_speed_optimizer->weight_ddds() << ","
  //                   << piecewise_jerk_speed_optimizer->weight_a_c() << ","
  //                   << piecewise_jerk_speed_optimizer->weight_s_ref() << ","
  //                   << piecewise_jerk_speed_optimizer->weight_ds_ref() << ","
  //                   << piecewise_jerk_speed_optimizer->weight_dds_slack() << ","
  //                   << piecewise_jerk_speed_optimizer->weight_ddds_slack() <<std::endl;
  //   speed_opt_input << "ref_s,ref_v,ref_a,ref_k,s_lb,s_ub,v_lb,v_ub"
  //                   << std::endl;
  //   for (int i = 0; i < num_of_knots; i++) {
  //     speed_opt_input << s_ref[i] << "," << ds_ref[i] << ","
  //                     << warm_start_val[2 * num_of_knots + i] << ","
  //                     << kappa_ref[i] << "," << s_bounds_[i].first << ","
  //                     << s_bounds_[i].second << "," << ds_bounds_[i].first
  //                     << "," << ds_bounds_[i].second << std::endl;
  //   }
  //   speed_opt_input.close();
  // }

  DrawDebugInfo(true);
  return true;
}

bool SpeedOptimizer::OptimizationWeightsSchedulerInit() {
  pnc::Interpolation2D::DataType s_xyz;
  pnc::Interpolation2D::DataType ds_xyz;
  pnc::Interpolation2D::DataType dds_xyz;
  pnc::Interpolation2D::DataType ddds_xyz;
  for (const auto& scheduler :
       config_.speed_optimizer_config().weights_scheduler().scheduler()) {
    s_xyz.push_back(std::make_tuple(scheduler.delta_v(), scheduler.delta_s(),
                                    scheduler.weights().s_ref()));
    ds_xyz.push_back(std::make_tuple(scheduler.delta_v(), scheduler.delta_s(),
                                     scheduler.weights().ds_ref()));
    dds_xyz.push_back(std::make_tuple(scheduler.delta_v(), scheduler.delta_s(),
                                      scheduler.weights().dds()));
    ddds_xyz.push_back(std::make_tuple(scheduler.delta_v(), scheduler.delta_s(),
                                       scheduler.weights().ddds()));
  }
  if (!s_ref_weights_scheduler_.Init(s_xyz)) {
    return false;
  }
  if (!ds_ref_weights_scheduler_.Init(ds_xyz)) {
    return false;
  }
  if (!dds_weights_scheduler_.Init(dds_xyz)) {
    return false;
  }
  if (!ddds_weights_scheduler_.Init(ddds_xyz)) {
    return false;
  }
  return true;
}
SpeedOptimizerWeights SpeedOptimizer::LookupOptimizerWights() {
  SpeedOptimizerWeights weights =
      config_.speed_optimizer_config().default_weights();
  if (!FindTargetObstacle()) {
    return weights;
  }
  double init_v = reference_line_info_->planning_start_point().v();
  const auto& st_boundary = target_obstacle_->st_boundary();
  double obs_distance = target_obstacle_->longitudinal_decision().has_overtake()
                            ? st_boundary.upper_left_point().s()
                            : st_boundary.bottom_left_point().s();
  double thw = FLAGS_longitudinal_follow_time_gap;
  double safe_distance = FLAGS_longitudinal_safe_distance;
  if (target_obstacle_ != nullptr && target_obstacle_->is_lead_vehicle()) {
    thw = PlatoonInstruction::Instance()->command().time_headway();
    safe_distance = PlatoonInstruction::Instance()->command().min_safe_following_distance();
    ADEBUG << "platoon-speed optimizer-thw and s0: " << thw << ", " << safe_distance;
  }
  double desired_distance = init_v * thw + safe_distance;
  double delta_s = obs_distance - desired_distance;
  double delta_v = (std::fmin(target_obstacle_->speed(),
                              reference_line_info_->cruise_speed()) -
                    init_v) *
                   3.6;

  double weights_s_ref =
      s_ref_weights_scheduler_.Interpolate(std::make_pair(delta_v, delta_s));
  double weights_ds_ref =
      ds_ref_weights_scheduler_.Interpolate(std::make_pair(delta_v, delta_s));
  double weights_dds =
      dds_weights_scheduler_.Interpolate(std::make_pair(delta_v, delta_s));
  double weights_ddds =
      ddds_weights_scheduler_.Interpolate(std::make_pair(delta_v, delta_s));

  weights.set_s_ref(weights_s_ref);
  weights.set_ds_ref(weights_ds_ref);
  weights.set_dds(weights_dds);
  weights.set_ddds(weights_ddds);

  // emergency brake
  if (pnc::TruckStateProvider::GetMaxDeceleration() != FLAGS_longitudinal_acceleration_lower_bound) {
    weights.set_ddds(weights_ddds * 0.1);
  }

  return weights;
}

bool SpeedOptimizer::FindTargetObstacle() {
  PathDecision* path_decision = reference_line_info_->path_decision();

  double closest_distance = std::numeric_limits<double>::infinity();

  SLBoundary platoon_leader_sl_boundary;
  if (LeadVehicle::Instance()->is_valided()) {
    // check overlap
    pnc::TruckState truck_state = pnc::TruckStateProvider::GetTruckState();
    pnc::PathPoint ego_pos;
    ego_pos.set_x(truck_state.tractor_state().x());
    ego_pos.set_y(truck_state.tractor_state().y());
    ego_pos.set_theta(truck_state.tractor_state().heading());
    pnc::Box2d ego_tractor_box = pnc::TruckHelper::TractorBox(ego_pos);
    SLBoundary ego_tractor_sl_boundary;
    if (!reference_line_info_->reference_line().GetSLBoundary(
            ego_tractor_box, &ego_tractor_sl_boundary)) {
      AERROR << "ego_tractor_sl_boundary get failed";
      return false;
    }

    if (!reference_line_info_->reference_line().GetSLBoundary(
            LeadVehicle::Instance()->obstacle_ptr()->bounding_box(),
            &platoon_leader_sl_boundary)) {
      AERROR << "platoon_leader_sl_boundary get failed";
      return false;
    }
    bool is_overlap = true;
    if (platoon_leader_sl_boundary.start_l() >
            ego_tractor_sl_boundary.end_l() ||
        platoon_leader_sl_boundary.end_l() <
            ego_tractor_sl_boundary.start_l()) {
      ADEBUG << "ego is not overlap with platoon leader";
      is_overlap = false;
    }

    if (is_overlap) {
      auto* obstacle_ptr = LeadVehicle::Instance()->obstacle_ptr().get();
      ADEBUG << "leading vehicle is valid, id: " << obstacle_ptr->id();
      const auto& st_boundary = obstacle_ptr->st_boundary();
      if (!st_boundary.IsEmpty()) {
        const auto& lon_decision = obstacle_ptr->longitudinal_decision();
        if (lon_decision.has_follow() || lon_decision.has_stop()) {
          double distance_m = std::numeric_limits<double>::infinity();
          if (lon_decision.has_stop()) {
            has_stop_obstacle_ = true;
            stop_obstacle_ = path_decision->Find(obstacle_ptr->id());
            distance_m = lon_decision.stop().distance_m();
          } else if (lon_decision.has_follow()) {
            distance_m = lon_decision.follow().distance_m();
          }
          if (closest_distance > distance_m) {
            closest_distance = distance_m;
            target_obstacle_ = obstacle_ptr;
          }
        } else {
          AERROR << "leading vehicle has not longitudinal decision";
        }
      } else {
        AERROR << "leading vehicle' st_boundary is empty";
      }
    }
  }

  for (const auto* obstacle_ptr : path_decision->obstacles().Items()) {
    const auto& st_boundary = obstacle_ptr->st_boundary();
    if (st_boundary.IsEmpty()) {
      continue;
    }
    const auto& lon_decision = obstacle_ptr->longitudinal_decision();
    if (lon_decision.has_follow() || lon_decision.has_stop()) {
      double distance_m = std::numeric_limits<double>::infinity();
      if (lon_decision.has_stop()) {
        has_stop_obstacle_ = true;
        stop_obstacle_ = path_decision->Find(obstacle_ptr->id());
        distance_m = lon_decision.stop().distance_m();
      } else if (lon_decision.has_follow()) {
        distance_m = lon_decision.follow().distance_m();
      }
      ADEBUG << "id, distance: " << obstacle_ptr->id() << ", " << distance_m;
      if (closest_distance > distance_m) {
        closest_distance = distance_m;
        target_obstacle_ = path_decision->Find(obstacle_ptr->id());
      }
    }
  }
  if (stop_obstacle_) {
    ADEBUG << "find stop obstacle, id: " << stop_obstacle_->id();
  }
  if (target_obstacle_) {
    ADEBUG << "find target obstacle, id: " << target_obstacle_->id();
    return true;
  }
  return false;
}

void SpeedOptimizer::GetTargetObstacleAcc() {
    std::string obs_id = "";
  double obs_v = 0.0;
  double obs_a = 0.0;

  if (target_obstacle_ != nullptr) {
    obs_id = target_obstacle_->id();
    obs_v = target_obstacle_->speed();
    obs_a = target_obstacle_->acceleration();
  }
  ADEBUG << "pre_obs_id_: " << pre_obs_id_;
  ADEBUG << "obs_id: " << obs_id;

  if (obs_id == pre_obs_id_) {
    double acc = (obs_v - pre_obs_v_) / (1 / FLAGS_planning_loop_rate);
    if (acc <= 5.0 && acc >= FLAGS_longitudinal_acceleration_lower_bound) {
      double a_temp = acc_mean_filter_.Update(acc);
      if (acc_mean_filter_.values_size() >= acc_mean_filter_.window_size()) {
        target_obstacle_acceleration_ = a_temp;
      } else {
        target_obstacle_acceleration_ = obs_a;
      }
    } else {
      AERROR << "Abnormal deceleration";
    }
  } else {
    target_obstacle_acceleration_ = obs_a;
    acc_mean_filter_.Clear();
  }
  target_obstacle_acceleration_ = pnc::Clamp(
      target_obstacle_acceleration_, 
      FLAGS_longitudinal_acceleration_lower_bound, 
      FLAGS_longitudinal_acceleration_upper_bound
  );
  
  ADEBUG << "pre_obs_v_: " << pre_obs_v_;
  ADEBUG << "obs_v: " << obs_v;
  ADEBUG << "target_obstacle_acceleration_: " << target_obstacle_acceleration_;

  pre_obs_id_ = obs_id;
  pre_obs_v_ = obs_v;
}

double SpeedOptimizer::GetObsTime(std::string obs_id) {
  if (obs_id != pre_obs_id_) {
    obs_start_time_ = pnc::Time::NowInSeconds();
  }
  pre_obs_id_ = obs_id;
  double obs_time = (pnc::Time::NowInSeconds() - obs_start_time_);
  constexpr double kMaxObstacleTime = 5.0;
  obs_time = pnc::Clamp(obs_time, 0.0, kMaxObstacleTime);
  return obs_time;
}

bool SpeedOptimizer::AddEndConstraints(double* const end_s,
                                       double* const end_v) {
  if (!end_s || !end_v) {
    return false;
  }
  if (!has_stop_obstacle_ || !stop_obstacle_) {
    return false;
  }
  if (!target_obstacle_ || (stop_obstacle_->id() != target_obstacle_->id())) {
    return false;
  }
  if (reference_line_info_->planning_start_point().v() < 0.5) {
    return false;
  }
  if (internal_->planning_status().lane_change_status().status() == LaneChangeStatus::LANE_CHANGE_PREPARE) {
    ADEBUG << " does not add end point in lane change prepare ";
    return false;
  }

  const double end_time = FLAGS_trajectory_time_length;
  double stop_distance =
      stop_obstacle_->st_boundary().longitudinal_distance_buffer();
  *end_s =
      std::fmax(0.0, stop_obstacle_->st_boundary().min_s() - stop_distance);
  // double init_v = reference_line_info_->planning_start_point().v();
  // double ttc = (*end_s) / init_v;
  if ((*end_s) > 50.0) {
    return false;
  }
  if ((*end_s) > reference_line_info_->cruise_speed() * end_time) {
    return false;
  }
  *end_v = 0.0;
  const auto& kine_state_pair = kine_limit_.GetLimit(end_time);
  if ((*end_s) < kine_state_pair.first.s ||
      (*end_s) > kine_state_pair.second.s) {
    ADEBUG << "The end_s does not satisfy the kinematic constraints";
    (*end_s) = std::fmax(kine_state_pair.first.s, std::fmin(kine_state_pair.second.s, (*end_s)));
    // return false;
  }
  if ((*end_v) < kine_state_pair.first.v) {
    ADEBUG << "The end_v does not satisfy the kinematic constraints";
    (*end_v) = std::fmax(kine_state_pair.first.v, std::fmin(kine_state_pair.second.v, (*end_v)));
    // return false;
  }
  if ((*end_s) < s_bounds_.back().first || (*end_s) > s_bounds_.back().second) {
    ADEBUG << "The end_s does not satisfy the boundary constraints";
    (*end_s) = std::fmax(s_bounds_.back().first,
                         std::fmin(s_bounds_.back().second, (*end_s)));
    // return false;
  }  
  return true;
}

double SpeedOptimizer::MinVelocity(const double t, const double init_v,
                                   const double init_a) {
  if (init_a <= FLAGS_comfortable_longitudinal_acceleration_lower_bound_by_speed_limit) {
    double v =
        init_v + FLAGS_comfortable_longitudinal_acceleration_lower_bound_by_speed_limit * t;
    return v >= 0 ? v : 0.0;
  }

  double temp_t =
      (init_a - FLAGS_comfortable_longitudinal_acceleration_lower_bound_by_speed_limit) /
      (-FLAGS_comfortable_longitudinal_jerk_lower_bound);
  
  if (temp_t >= t) {
    double v = init_v + init_a * t +
               0.5 * FLAGS_comfortable_longitudinal_jerk_lower_bound * t * t;
    return v >= 0 ? v : 0.0;
  }

  double v =
      init_v + init_a * temp_t +
      0.5 * FLAGS_comfortable_longitudinal_jerk_lower_bound * temp_t * temp_t;
  v = v +
      FLAGS_comfortable_longitudinal_acceleration_lower_bound_by_speed_limit * (t - temp_t);
  return v >= 0 ? v : 0.0;
}


std::string SpeedOptimizer::DebugString() const {
  std::stringstream ss;
  ss << "SpeedOptimizer Task DebugString:\n";
  ss << "a bound: [" << pnc::TruckStateProvider::GetMaxDeceleration() << " , "
     << FLAGS_longitudinal_acceleration_upper_bound << "]";
  ss << "  a comfortable bound: ["
     << FLAGS_comfortable_longitudinal_acceleration_lower_bound << " , "
     << pnc::TruckStateProvider::GetComfortableAcceleration() << "]\n";
  ss << "jerk bound: [" << FLAGS_longitudinal_jerk_lower_bound << " , "
     << FLAGS_longitudinal_jerk_upper_bound << "]";
  ss << "  jerk comfortable bound: ["
     << FLAGS_comfortable_longitudinal_jerk_lower_bound << " , "
     << FLAGS_comfortable_longitudinal_jerk_upper_bound << "]\n";
  ss << "a slack bound: ["
     << pnc::TruckStateProvider::GetMaxDeceleration() -
            FLAGS_comfortable_longitudinal_acceleration_lower_bound
     << " , "
     << FLAGS_longitudinal_acceleration_upper_bound -
            pnc::TruckStateProvider::GetComfortableAcceleration()
     << "]\n";
  ss << "jerk slack bound: ["
     << FLAGS_longitudinal_jerk_lower_bound -
            FLAGS_comfortable_longitudinal_jerk_lower_bound
     << " , "
     << FLAGS_longitudinal_jerk_upper_bound -
            FLAGS_comfortable_longitudinal_jerk_upper_bound
     << "]\n";

  const auto& weight_config =
      config_.speed_optimizer_config().default_weights();
  std::string out_str;
  ::google::protobuf::TextFormat::PrintToString(weight_config, &out_str);
  ss << out_str;

  return ss.str();
}

void SpeedOptimizer::DrawDebugInfo(const bool res) {
  if (!internal_) {
    return;
  }
  pnc::Debug* debug_info = internal_->mutable_debug_info();
  int size = debug_info->charts_size();
  for (int i = 0; i < size; i++) {
    auto iter = debug_info->mutable_charts(i);
    if (iter->title() == "s-t") {
      if (res) {
        auto line_ptr = iter->add_line();
        line_ptr->set_label("QP");
        (*line_ptr->mutable_properties())["color"] = "r";
        // (*line_ptr->mutable_properties())["linestyle"] = "dashed";
        for (const auto& speed_point : reference_line_info_->speed_data()) {
          pnc::Point2D* point2d = line_ptr->add_point();
          point2d->set_x(speed_point.t());
          point2d->set_y(speed_point.s());
        }
      }

      if (reference_line_info_->st_graph_data().st_boundaries().size() > 0) {
        // s_up
        auto s_upper_line_ptr = iter->add_line();
        s_upper_line_ptr->set_label("s_ub");
        (*s_upper_line_ptr->mutable_properties())["color"] = "k";
        (*s_upper_line_ptr->mutable_properties())["linestyle"] = "dashed";
        for (int j = 0; j < s_bounds_.size(); j++) {
          pnc::Point2D* point2d = s_upper_line_ptr->add_point();
          point2d->set_x(j * 0.1);
          point2d->set_y(s_bounds_[j].second);
        }
        // s_lb
        auto s_lower_line_ptr = iter->add_line();
        s_lower_line_ptr->set_label("s_lb");
        (*s_lower_line_ptr->mutable_properties())["color"] = "k";
        (*s_lower_line_ptr->mutable_properties())["linestyle"] = "dashed";
        for (int j = 1; j < s_bounds_.size() - 1; j++) {
          pnc::Point2D* point2d = s_lower_line_ptr->add_point();
          point2d->set_x(j * 0.1);
          point2d->set_y(s_bounds_[j].first);
        }
      }

      // lower_kine_s_bound
      auto kine_s_lower_line_ptr = iter->add_line();
      kine_s_lower_line_ptr->set_label("kine_s_lb");
      (*kine_s_lower_line_ptr->mutable_properties())["color"] = "b";
      (*kine_s_lower_line_ptr->mutable_properties())["linestyle"] = "dashed";
      for (int j = 0; j < lower_kine_state_.size() - 1; j++) {
        pnc::Point2D* point2d = kine_s_lower_line_ptr->add_point();
        point2d->set_x(j * 0.1);
        point2d->set_y(lower_kine_state_[j].s);
      }
    } else if (iter->title() == "v-t") {
      if (target_obstacle_ != nullptr) {
        auto line_ptr = iter->add_line();
        line_ptr->set_label("obs_v");
        (*line_ptr->mutable_properties())["color"] = "b";
        (*line_ptr->mutable_properties())["linestyle"] = "dotted";
        for (int i = 0;
             i < target_obstacle_->trajectory().trajectory_point_size(); ++i) {
          pnc::Point2D* point2d = line_ptr->add_point();
          double t = target_obstacle_->trajectory()
                         .trajectory_point(i)
                         .relative_time();
          double v = target_obstacle_->trajectory().trajectory_point(i).v();
          if (target_obstacle_->is_lead_vehicle() == false) {
            v = v + target_obstacle_acceleration_ * t;
          }
          point2d->set_x(t);
          point2d->set_y(v);
        }
      }
      if (res) {
        auto line_ptr = iter->add_line();
        line_ptr->set_label("QP");
        (*line_ptr->mutable_properties())["color"] = "r";
        // (*line_ptr->mutable_properties())["linestyle"] = "dashed";
        for (const auto& speed_point : reference_line_info_->speed_data()) {
          pnc::Point2D* point2d = line_ptr->add_point();
          point2d->set_x(speed_point.t());
          point2d->set_y(speed_point.v());
        }
      }

      // speed bound
      auto speed_line_ptr = iter->add_line();
      speed_line_ptr->set_label("speed_bound");
      (*speed_line_ptr->mutable_properties())["color"] = "g";
      (*speed_line_ptr->mutable_properties())["linestyle"] = "dashed";
      for (int j = 0; j < ds_bounds_.size(); j++) {
        pnc::Point2D* point2d = speed_line_ptr->add_point();
        point2d->set_x(j * 0.1);
        point2d->set_y(ds_bounds_[j].second);
      }

      // lower_kine_s_bound
      auto kine_s_lower_line_ptr = iter->add_line();
      kine_s_lower_line_ptr->set_label("kine_v_lb");
      (*kine_s_lower_line_ptr->mutable_properties())["color"] = "b";
      (*kine_s_lower_line_ptr->mutable_properties())["linestyle"] = "dashed";
      for (int j = 0; j < lower_kine_state_.size() - 1; j++) {
        pnc::Point2D* point2d = kine_s_lower_line_ptr->add_point();
        point2d->set_x(j * 0.1);
        point2d->set_y(lower_kine_state_[j].v);
      }

    } else if (iter->title() == "a-t") {
      if (res) {
        auto line_ptr = iter->add_line();
        line_ptr->set_label("QP");
        (*line_ptr->mutable_properties())["color"] = "r";
        // (*line_ptr->mutable_properties())["linestyle"] = "dashed";
        for (const auto& speed_point : reference_line_info_->speed_data()) {
          pnc::Point2D* point2d = line_ptr->add_point();
          point2d->set_x(speed_point.t());
          point2d->set_y(speed_point.a());
        }
      }

      // // acc upper bound
      // auto acc_upper_line_ptr = iter->add_line();
      // acc_upper_line_ptr->set_label("acc_ub");
      // (*acc_upper_line_ptr->mutable_properties())["color"] = "g";
      // (*acc_upper_line_ptr->mutable_properties())["linestyle"] = "dashed";
      // for (int j = 0; j < 81; j++) {
      //   pnc::Point2D* point2d = acc_upper_line_ptr->add_point();
      //   point2d->set_x(j * 0.1);
      //   point2d->set_y(FLAGS_longitudinal_acceleration_upper_bound);
      // }

      // // acc lower bound
      // auto acc_lower_line_ptr = iter->add_line();
      // acc_lower_line_ptr->set_label("acc_lb");
      // (*acc_lower_line_ptr->mutable_properties())["color"] = "b";
      // (*acc_lower_line_ptr->mutable_properties())["linestyle"] = "dashed";
      // for (int j = 0; j < 81; j++) {
      //   pnc::Point2D* point2d = acc_lower_line_ptr->add_point();
      //   point2d->set_x(j * 0.1);
      //   point2d->set_y(pnc::TruckStateProvider::GetMaxDeceleration());
      // }
    }
  }

  // draw jerk
  if (res) {
    pnc::Chart* jerk_chart = debug_info->add_charts();
    jerk_chart->set_title("jerk-t");
    jerk_chart->mutable_options()->mutable_x()->set_min(0);
    jerk_chart->mutable_options()->mutable_x()->set_max(9);
    jerk_chart->mutable_options()->mutable_x()->set_label_string("t(s)");
    jerk_chart->mutable_options()->mutable_y()->set_min(
        FLAGS_longitudinal_jerk_lower_bound * 1.1);
    jerk_chart->mutable_options()->mutable_y()->set_max(
        FLAGS_longitudinal_jerk_upper_bound * 1.1);
    jerk_chart->mutable_options()->mutable_y()->set_label_string("jerk(m/s^3)");
    auto qp_jerk_line = jerk_chart->add_line();
    qp_jerk_line->set_label("QP");
    (*qp_jerk_line->mutable_properties())["color"] = "r";
    for (const auto& speed_point : reference_line_info_->speed_data()) {
      pnc::Point2D* point2d = qp_jerk_line->add_point();
      point2d->set_x(speed_point.t());
      point2d->set_y(speed_point.da());
    }
  }
}

const Obstacle* SpeedOptimizer::FindCrossingObstacleInTurn(Frame* const frame) {
  // Condition 1: must be in PLATOON mode
  if (internal_->planning_status().platooning_status().pattern_type()
      != PatternType::PLATOON) {
    return nullptr;
  }
  // Condition 2: lead vehicle must be valid
  if (!LeadVehicle::Instance()->is_valided()) {
    return nullptr;
  }
  // Condition 3: heading difference between leader and ego > 20 deg (turning)
  double heading_diff = std::fabs(pnc::NormalizeAngle(
      LeadVehicle::Instance()->current_path_point().theta()
      - frame->planning_start_point().path_point().theta()));
  if (heading_diff < 20.0 / 180.0 * M_PI) {
    return nullptr;
  }

  // Condition 4: find a dynamic crossing obstacle
  PathDecision* path_decision = reference_line_info_->path_decision();
  double ego_end_s = reference_line_info_->tractor_sl_boundary().end_s();
  for (const auto* obs : path_decision->obstacles().Items()) {
    if (obs->is_occ()) continue;
    if (obs->speed() < 3.0) continue;  // must be dynamic

    // Compute heading angle for both primary and fallback checks
    double obs_heading = obs->perception_obstacle().heading();
    double ego_heading = frame->planning_start_point().path_point().theta();
    double angle_diff = std::fabs(pnc::NormalizeAngle(obs_heading - ego_heading));

    // Condition 4: check if this obstacle qualifies as crossing
    const auto* mutable_obs = path_decision->Find(obs->id());
    if (mutable_obs == nullptr) continue;
    const auto& st_boundary = mutable_obs->st_boundary();
    bool st_valid = !st_boundary.IsEmpty();
    bool decision_valid = false;
    if (st_valid) {
      const auto& lon_decision = mutable_obs->longitudinal_decision();
      decision_valid = lon_decision.has_follow() || lon_decision.has_stop();
    }

    bool is_crossing_candidate = false;
    if (st_valid && decision_valid) {
      // Primary: ST boundary available and decision confirms interaction
      is_crossing_candidate = true;
    } else if (!st_valid && obs->id() == prev_crossing_obs_id_) {
      // Fallback: ST boundary empty but was crossing in previous frame
      double elapsed = pnc::Time::NowInSeconds() - crossing_obs_first_detect_time_;
      bool angle_valid = (angle_diff > 20.0 / 180.0 * M_PI &&
                          angle_diff < 170.0 / 180.0 * M_PI);
      if (elapsed <= 1.0 && angle_valid) {
        crossing_obs_first_detect_time_ = pnc::Time::NowInSeconds();
        is_crossing_candidate = true;
      } else {
        continue;
      }
    } else {
      continue;
    }

    // Condition 5: obstacle must be in front of ego within 60m
    SLBoundary obs_sl;
    if (!reference_line_info_->reference_line().GetSLBoundary(
            obs->bounding_box(), &obs_sl)) {
      continue;
    }
    double forward_dist = obs_sl.start_s() - ego_end_s;
    if (forward_dist < 0 || forward_dist > 60.0) continue;

    // Condition 5b: lateral distance must be within reasonable range
    double lateral_dist = std::min(std::fabs(obs_sl.start_l()),
                                   std::fabs(obs_sl.end_l()));
    if (lateral_dist > 10.0) continue;

    // Condition 6: crossing point must be between ego and lead vehicle
    SLBoundary leader_sl;
    bool has_leader_sl = false;
    if (LeadVehicle::Instance()->is_trailer_valided()) {
      has_leader_sl = reference_line_info_->reference_line().GetSLBoundary(
          LeadVehicle::Instance()->trailer_obstacle_ptr()->bounding_box(),
          &leader_sl);
    }
    if (!has_leader_sl && LeadVehicle::Instance()->is_valided()) {
      has_leader_sl = reference_line_info_->reference_line().GetSLBoundary(
          LeadVehicle::Instance()->obstacle_ptr()->bounding_box(),
          &leader_sl);
    }
    if (has_leader_sl) {
      double leader_rear_s = leader_sl.end_s();
      if (obs_sl.start_s() > leader_rear_s) continue;
    } else {
      continue;
    }

    // Update crossing obstacle memory
    if (obs->id() != prev_crossing_obs_id_) {
      prev_crossing_obs_id_ = obs->id();
      crossing_obs_first_detect_time_ = pnc::Time::NowInSeconds();
    }

    AINFO << "[SpeedOptimizer] Found crossing obstacle in turn: id=" << obs->id()
          << ", v=" << obs->speed() << ", s=" << forward_dist
          << ", angle_diff=" << angle_diff * 180.0 / M_PI
          << ", st_empty=" << !st_valid;
    return obs;
  }
  return nullptr;
}

void SpeedOptimizer::CreateLogFile(std::fstream& log_file,
                                   const std::string& name) {
  time_t raw_time;
  std::time(&raw_time);
  std::tm time_tm;
  localtime_r(&raw_time, &time_tm);

  // std::string dir = getenv("HOME");
  // std::string dir = "/opt/cache/planning";
  std::string dir = "/deepway/log";
  dir += "/speed_optimizer_log";

  if (access(dir.c_str(), 0) == -1) {
    std::string command = "mkdir -p " + dir;
    int ret = system(command.c_str());
    if (ret != 0) { return; }
  }

  char time_str[80];
  strftime(time_str, 80, "%F-%H%M%S_", &time_tm);
  dir = dir + "/" + time_str + name + ".csv";
  // dir = dir + "/" + name + ".csv";

  log_file.close();
  log_file.open(dir.c_str(), std::ios_base::out);
  log_file.flags(std::ios::fixed);
}

}  // namespace planning
}  // namespace deepway
