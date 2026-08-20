/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/obstacle_selector.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/ego_geometry.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/planning_gflags/planning_gflags.h"
#include "platoon/lead_vehicle.h"

#include <algorithm>
#include <cmath>

namespace deepway {
namespace planning {
namespace {

// path_decision 的领航车是预测流拷贝，is_lead_vehicle_ 为 false，只能按 id 比。
bool IsPlatoonLeader(const Obstacle* const obs_ptr) {
  if (obs_ptr->is_lead_vehicle() || obs_ptr->id() == "virtual_leader") {
    return true;
  }
  const auto* lead = LeadVehicle::Instance();
  return lead->is_valided() && lead->obstacle_ptr() != nullptr &&
         obs_ptr->id() == lead->obstacle_ptr()->id();
}

// 车辆尺寸下限，抵消感知偏小带来的预测不确定性。
constexpr double kMinVehicleLength = 4.5;  // m
constexpr double kMinVehicleWidth = 1.8;   // m

}  // namespace

void ObstacleSelector::Init(const std::shared_ptr<PlanningInternal>& internal,
                            const MultiCandiTrajOptimizerConfig& config) {
  internal_ = internal;
  config_ = config;
  truck_config_ = pnc::TruckConfigProvider::GetConfig();
  horizon_ = config_.horizon();
  dt_ = config_.time_step();
}

bool ObstacleSelector::Select(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::vector<State>& X_ref, const double conflict_range,
    std::vector<ConstraintObstacle>* const selected) {
  if (frame == nullptr || selected == nullptr ||
      static_cast<int>(X_ref.size()) != horizon_ + 1) {
    return false;
  }
  selected->clear();

  if (reference_line_info == nullptr) {
    return false;
  }
  // EUDM 的 relative_time 以规划起点为原点；拿不到原点就当没有 EUDM 输出。
  if (!EudmTimeOrigin(eudm_scenario_, &eudm_t0_)) {
    eudm_scenario_ = nullptr;
  }
  const auto& obstacles =
      reference_line_info->path_decision()->obstacles().Items();
  double ego_start_s = reference_line_info->tractor_sl_boundary().start_s();
  SLBoundary leader_sl;
  bool has_leader_sl = false;
  const auto* lead_vehicle = LeadVehicle::Instance();
  if (lead_vehicle != nullptr && lead_vehicle->is_valided() &&
      lead_vehicle->obstacle_ptr() != nullptr) {
    has_leader_sl = reference_line_info->reference_line().GetSLBoundary(
        lead_vehicle->obstacle_ptr()->bounding_box(), &leader_sl);
  }
  for (const auto& obs_ptr : obstacles) {
    if (obs_ptr == nullptr || obs_ptr->is_virtual()) {
      continue;
    }

    if (obs_ptr->is_occ()) {
      if (obs_ptr->is_lead_vehicle() || !obs_ptr->is_static()) {
        continue;
      }
      if (internal_->planning_status().scenario_status().scenario_type() !=
          pnc::ScenarioType::PLATOON_TOLL_GATE) {
        continue;
      }
    }

    SLBoundary sl_boundary = obs_ptr->sl_boundary();

    // 后方障碍物只有拿得到 EUDM 交互推演时才进约束
    const EudmTrajectory* eudm_traj = FindEudmPrediction(obs_ptr);
    const bool is_behind_ego = sl_boundary.end_s() < ego_start_s;
    if (is_behind_ego && eudm_traj == nullptr) {
      ADEBUG << "obstacle[" << obs_ptr->id()
             << "] is behind ego without eudm prediction, skip";
      continue;
    }
    // 领航车的纵向间距由编队 CACC 维持，不进碰撞投影
    if (IsPlatoonLeader(obs_ptr)) {
      ADEBUG << "obstacle[" << obs_ptr->id() << "] is platoon leader, skip";
      continue;
    }
    ADEBUG << "obstacle[" << obs_ptr->id()
           << "], has_follow: " << obs_ptr->longitudinal_decision().has_follow()
           << ", has_stop: " << obs_ptr->longitudinal_decision().has_stop()
           << ", has_ignore: " << obs_ptr->longitudinal_decision().has_ignore();
    if (obs_ptr->longitudinal_decision().has_stop() ||
        obs_ptr->longitudinal_decision().has_ignore()) {
      ADEBUG << "obstacle[" << obs_ptr->id() << "] is stopped/ignored, skip";
      continue;
    }
    if (obs_ptr->longitudinal_decision().has_follow() &&
        sl_boundary.start_s() >
            reference_line_info->tractor_sl_boundary().end_s() &&
        (sl_boundary.start_l() < 1.5 && sl_boundary.end_l() > -1.5)) {
      ADEBUG << "obstacle[" << obs_ptr->id()
             << "] is followed and in front of ego, skip";
      continue;
    }

    if (has_leader_sl && sl_boundary.start_s() > leader_sl.start_s() &&
        sl_boundary.start_l() < leader_sl.end_l() &&
        sl_boundary.end_l() > leader_sl.start_l()) {
      ADEBUG << "obstacle[" << obs_ptr->id()
             << "] is ahead of the platoon leader in its lane, skip";
      continue;
    }

    // 对向车
    if (obs_ptr->speed() * cos(obs_ptr->perception_obstacle().heading()) <
        -1.0) {
      if (obs_ptr->perception_obstacle().type() ==
              pnc::PerceptionObstacle::VEHICLE &&
          obs_ptr->perception_obstacle().position().x() >=
              FLAGS_longitudinal_range_oncoming_vehicle) {
        ADEBUG << "obstacle is oncoming vehicle, x: "
               << obs_ptr->perception_obstacle().position().x();
        continue;
      } else if (obs_ptr->perception_obstacle().type() ==
                     pnc::PerceptionObstacle::BICYCLE &&
                 obs_ptr->perception_obstacle().position().x() >=
                     (FLAGS_longitudinal_range_oncoming_vehicle / 2)) {
        ADEBUG << "obstacle is oncoming bicycle, x: "
               << obs_ptr->perception_obstacle().position().x();
        continue;
      }
    }

    ConstraintObstacle obs;
    obs.obstacle_ptr = obs_ptr;

    double obst_length = obs_ptr->perception_obstacle().length();
    double obst_width = obs_ptr->perception_obstacle().width();

    if (obs_ptr->perception_obstacle().type() ==
        pnc::PerceptionObstacle::VEHICLE) {
      obst_length = std::max(obst_length, kMinVehicleLength);
      obst_width = std::max(obst_width, kMinVehicleWidth);
    }
    obs.half_length = 0.5 * obst_length;
    obs.half_width = 0.5 * obst_width;
    // 预测末点时刻：GetPointAtTime 超出末点会返回末点本身，读它的
    // relative_time 就拿到有效长度，预测长过 horizon 时正好等于 horizon
    const double pred_end =
        obs_ptr->GetPointAtTime(horizon_ * dt_).relative_time();
    for (int i = 0; i <= horizon_; ++i) {
      const double t = i * dt_;
      State pred_state;
      if (eudm_traj != nullptr &&
          InterpolateEudmState(*eudm_traj, eudm_t0_ + t, &pred_state)) {
        obs.prediction.emplace_back(pred_state);
        continue;
      }
      if (t > pred_end && !obs.prediction.empty()) {
        // 预测比 horizon 短：末点之后按末点速度匀速外推。直接用 GetPointAtTime
        // 会把车钉在末点，自车得去追一辆早就开走的车，尾段凭空多一堵墙。
        // 静态障碍物 v=0，外推即原地不动，行为不变。
        pred_state = obs.prediction.back();
        pred_state(0) += pred_state(3) * std::cos(pred_state(2)) * dt_;
        pred_state(1) += pred_state(3) * std::sin(pred_state(2)) * dt_;
        obs.prediction.emplace_back(pred_state);
        continue;
      }
      const pnc::TrajectoryPoint point = obs_ptr->GetPointAtTime(t);
      pred_state << point.path_point().x(), point.path_point().y(),
          point.path_point().theta(), point.v();
      obs.prediction.emplace_back(pred_state);
    }

    // EUDM 推演与原始预测的偏差
    if (eudm_traj != nullptr) {
      double max_dev = 0.0;
      for (int i = 0; i <= horizon_; ++i) {
        const pnc::TrajectoryPoint p = obs_ptr->GetPointAtTime(i * dt_);
        max_dev = std::max(
            max_dev, std::hypot(obs.prediction[i](0) - p.path_point().x(),
                                obs.prediction[i](1) - p.path_point().y()));
      }
      ADEBUG << "[MultiCandiOpt] obst " << obs_ptr->id()
             << " eudm-vs-raw max_dev=" << max_dev
             << "m rear=" << is_behind_ego;
    }
    if (!IsRelevant(obs, X_ref, conflict_range)) {
      ADEBUG << "obstacle[" << obs_ptr->id()
             << "] stays clear of the reference all horizon, skip";
      continue;
    }
    selected->push_back(obs);
  }

  return true;
}

const EudmTrajectory* ObstacleSelector::FindEudmPrediction(
    const Obstacle* const obs_ptr) const {
  if (eudm_scenario_ == nullptr || obs_ptr == nullptr || obs_ptr->is_occ()) {
    return nullptr;
  }
  const double t_end = eudm_t0_ + horizon_ * dt_;
  return FindEudmTrajectory(eudm_scenario_, obs_ptr->id(), t_end);
}

bool ObstacleSelector::IsRelevant(const ConstraintObstacle& obs,
                                  const std::vector<State>& X_ref,
                                  const double conflict_range) const {
  // OCC 的约束建在感知多边形上，外接半径不一定被盒子覆盖，一律保留。
  if (obs.obstacle_ptr->is_occ()) {
    return true;
  }
  // 碰撞多边形含在以障碍物中心为心、两者外接半径之和为半径的圆内。√2 是
  // SignedDistance 作为真实距离下界的最坏比值（最近特征为顶点）。
  const double v = X_ref[0](3);
  const double reach =
      EgoCollisionReach(truck_config_,
                        SpeedDependentLonMargin(config_.constraint_config(), v),
                        SpeedDependentLatMargin(config_.constraint_config(), v)) +
      std::hypot(obs.half_length, obs.half_width) + M_SQRT2 * conflict_range;
  const double reach_sq = reach * reach;
  for (int i = 0; i <= horizon_; ++i) {
    if ((obs.prediction[i].head<2>() - X_ref[i].head<2>()).squaredNorm() <
        reach_sq) {
      return true;
    }
  }
  return false;
}

}  // namespace planning
}  // namespace deepway
