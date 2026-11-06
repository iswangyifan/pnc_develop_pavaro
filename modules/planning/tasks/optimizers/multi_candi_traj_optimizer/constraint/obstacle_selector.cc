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
#include <utility>

namespace deepway {
namespace planning {
namespace {

// 车辆尺寸下限，抵消感知偏小带来的预测不确定性。
constexpr double kMinVehicleLength = 4.5;  // m
constexpr double kMinVehicleWidth = 1.8;   // m
constexpr double kOccStaticSpeed = 0.5;  // m/s

}  // namespace

bool ObstacleSelector::IsPlatoonLeader(const Obstacle* const obs_ptr) {
  if (obs_ptr->is_lead_vehicle() || obs_ptr->id() == "virtual_leader") {
    return true;
  }
  const auto* lead = LeadVehicle::Instance();
  return lead->is_valided() && lead->obstacle_ptr() != nullptr &&
         obs_ptr->id() == lead->obstacle_ptr()->id();
}

// occ 本体轮廓：Obstacle 中的多边形已是凸包，原点取重心、航向取 0
bool ObstacleSelector::OccBodyOutline(const Obstacle& obs,
                                      std::vector<PolyPoint>* const local,
                                      State* const pose) {
  const auto& corners = obs.polygon().corners();
  if (!obs.polygon().is_convex() || corners.size() < 3) {
    return false;
  }
  PolyPoint center(0.0, 0.0);
  for (const auto& c : corners) {
    center += PolyPoint(c.x(), c.y());
  }
  center /= static_cast<double>(corners.size());
  local->clear();
  local->reserve(corners.size());
  for (const auto& c : corners) {
    local->emplace_back(c.x() - center.x(), c.y() - center.y());
  }
  *pose = State(center.x(), center.y(), 0.0, 0.0);
  return true;
}

bool ObstacleSelector::PolygonBodyLocal(const Obstacle& obs,
                                        std::vector<PolyPoint>* const local) {
  const auto& corners = obs.polygon().corners();
  if (!obs.polygon().is_convex() || corners.size() < 3) {
    return false;
  }
  const auto& po = obs.perception_obstacle();
  const double cos_h = std::cos(po.heading());
  const double sin_h = std::sin(po.heading());
  local->clear();
  local->reserve(corners.size());
  for (const auto& c : corners) {
    const double dx = c.x() - po.position().x();
    const double dy = c.y() - po.position().y();
    local->emplace_back(dx * cos_h + dy * sin_h, -dx * sin_h + dy * cos_h);
  }
  return true;
}

State ObstacleSelector::RawPredictionAt(const Obstacle& obs, const double t,
                                        const double dt, const double pred_end,
                                        const State* const prev) {
  State state;
  if (t > pred_end && prev != nullptr) {
    // 预测比 horizon 短时末点后按末点速度匀速外推，只供纵向间距估计，不建约束
    // （见 RawPredictionLastStep）。
    state = *prev;
    state(0) += state(3) * std::cos(state(2)) * dt;
    state(1) += state(3) * std::sin(state(2)) * dt;
    return state;
  }
  const pnc::TrajectoryPoint point = obs.GetPointAtTime(t);
  state << point.path_point().x(), point.path_point().y(),
      point.path_point().theta(), point.v();
  return state;
}

int ObstacleSelector::RawPredictionLastStep(const Obstacle& obs,
                                            const double t0, const double dt,
                                            const int horizon) {
  // 末点车速低于此值时外推就是停在原地，可以照常建约束
  constexpr double kStoppedSpeed = 0.5;  // m/s
  // 预测没给满说明远端不可信，直线外推在弯道里会偏进自车道（L4-42649）
  const pnc::TrajectoryPoint end = obs.GetPointAtTime(t0 + horizon * dt);
  if (std::abs(end.v()) < kStoppedSpeed) {
    return horizon;
  }
  const int last =
      static_cast<int>(std::floor((end.relative_time() - t0) / dt + 1e-6));
  return std::max(0, std::min(horizon, last));
}

bool ObstacleSelector::UseShortPrediction(
    const ReferenceLineInfo& ref_line_info, const Obstacle& obs,
    const State& ego) {
  // 约两个半车道，按中心横向距离算
  constexpr double kFarLateralDist = 9.0;  // m
  pnc::SLPoint ego_sl;
  if (!ref_line_info.reference_line().XYToSL(pnc::Vec2d(ego(0), ego(1)),
                                             &ego_sl)) {
    return false;
  }
  const SLBoundary& sl = obs.sl_boundary();
  const double obs_l = 0.5 * (sl.start_l() + sl.end_l());
  return sl.end_s() < ego_sl.s() ||
         std::abs(obs_l - ego_sl.l()) > kFarLateralDist;
}

void ObstacleSelector::Init(const MultiCandiTrajOptimizerConfig& config) {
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
  pred_t0_ = FLAGS_enable_obstacle_time_alignment
                 ? frame->planning_start_point().relative_time()
                 : 0.0;
  // 关闭时用感知原始预测；推演仍要查询，后方目标放行和车道线约束依赖它
  const bool use_eudm_pred = config_.constraint_config().use_eudm_prediction();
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

    std::vector<PolyPoint> occ_local;
    State occ_pose;
    bool use_occ_polygon = false;
    if (obs_ptr->is_occ()) {
      if (obs_ptr->is_lead_vehicle() ||
          std::fabs(obs_ptr->speed()) >= kOccStaticSpeed) {
        continue;
      }

      if (frame->planning_start_point().v() > 20.0) {
        continue;
      }

      // occ 没有 box，轮廓取不到就不进约束
      use_occ_polygon = OccBodyOutline(*obs_ptr, &occ_local, &occ_pose);
      if (!use_occ_polygon) {
        continue;
      }
    }

    // 用多边形几何的目标，SL 已按多边形算好
    const SLBoundary& sl_boundary = obs_ptr->sl_boundary();

    // 后方障碍物只有拿得到 EUDM 交互推演时才进约束
    const EudmTrajectory* eudm_traj = FindEudmPrediction(obs_ptr);
    const bool is_behind_ego = sl_boundary.end_s() < ego_start_s;
    if (is_behind_ego && eudm_traj == nullptr) {
      ADEBUG << "obstacle[" << obs_ptr->id()
             << "] is behind ego without eudm prediction, skip";
      continue;
    }

    if (sl_boundary.end_s() < ego_start_s - 20.0) {
      ADEBUG << "obstacle[" << obs_ptr->id()
             << "] is far behind ego, skip";
      continue;
    }
    // 横向与自车车身重叠的后车只能是跟车，车距由其自行保持
    const SLBoundary& ego_sl = reference_line_info->tractor_sl_boundary();
    if (is_behind_ego && sl_boundary.start_l() < ego_sl.end_l() &&
        sl_boundary.end_l() > ego_sl.start_l()) {
      ADEBUG << "obstacle[" << obs_ptr->id()
             << "] is right behind ego, skip";
      continue;
    }
    // 领航车的纵向间距由编队 CACC 维持，不进碰撞投影
    if (IsPlatoonLeader(obs_ptr)) {
      ADEBUG << "obstacle[" << obs_ptr->id() << "] is platoon leader, skip";
      continue;
    }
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
    FillLeadFlags(frame, obs_ptr->id(), &obs.is_lead);

    // 开关打开且有长宽的目标：多边形定义在自身位姿下，随预测位姿摆放
    if (use_occ_polygon) {
      obs.body_local = std::move(occ_local);
    } else if (!obs_ptr->use_polygon_geometry() ||
               !PolygonBodyLocal(*obs_ptr, &obs.body_local)) {
      double obst_length = obs_ptr->perception_obstacle().length();
      double obst_width = obs_ptr->perception_obstacle().width();
      if (obs_ptr->perception_obstacle().type() ==
          pnc::PerceptionObstacle::VEHICLE) {
        obst_length = std::max(obst_length, kMinVehicleLength);
        obst_width = std::max(obst_width, kMinVehicleWidth);
      }
      // 感知给的是盒子，在此转为多边形
      obs.body_local =
          BuildBoxCorners(0.0, 0.0, 0.0, 0.5 * obst_length, 0.5 * obst_width);
    }
    // 此处规范化一次，之后每步摆放只需 RotateToBottomStart
    NormalizeConvex(&obs.body_local);
    if (obs.body_local.size() < 3) {
      ADEBUG << "obstacle[" << obs_ptr->id() << "] has no usable outline, skip";
      continue;
    }
    for (const auto& v : obs.body_local) {
      obs.circumradius = std::max(obs.circumradius, v.norm());
    }
    if (use_occ_polygon) {
      // occ 静止，逐步位姿都是同一个；轮廓已在世界系，原点即重心、航向为 0
      obs.prediction.assign(horizon_ + 1, occ_pose);
      if (!IsRelevant(obs, X_ref, conflict_range)) {
        continue;
      }
    selected->push_back(std::move(obs));
      continue;
    }
    const bool short_pred =
        UseShortPrediction(*reference_line_info, *obs_ptr, X_ref[0]);
    const double pred_time =
        short_pred ? config_.constraint_config().rear_far_pred_time()
                   : config_.constraint_config().normal_pred_time();
    obs.last_step =
        std::min(horizon_, static_cast<int>(pred_time / dt_ + 1e-6));
    if (short_pred) {
      ADEBUG << "obstacle[" << obs_ptr->id()
             << "] is behind or far aside, prediction cut at step "
             << obs.last_step;
    }
    // 预测末点时刻：GetPointAtTime 超出末点时返回末点，其 relative_time 即有效长度
    const double pred_end =
        obs_ptr->GetPointAtTime(pred_t0_ + horizon_ * dt_).relative_time();
    const int raw_last =
        RawPredictionLastStep(*obs_ptr, pred_t0_, dt_, horizon_);
    for (int i = 0; i <= horizon_; ++i) {
      const double t = i * dt_;
      State pred_state;
      if (use_eudm_pred && eudm_traj != nullptr &&
          InterpolateEudmState(*eudm_traj, eudm_t0_ + t, &pred_state)) {
        obs.prediction.emplace_back(pred_state);
        continue;
      }
      // 退回原始预测且已过末点的步不建约束
      if (i > raw_last) {
        obs.last_step = std::min(obs.last_step, i - 1);
      }
      obs.prediction.emplace_back(RawPredictionAt(
          *obs_ptr, pred_t0_ + t, dt_, pred_end,
          obs.prediction.empty() ? nullptr : &obs.prediction.back()));
    }

    // EUDM 推演与原始预测的偏差
    if (use_eudm_pred && eudm_traj != nullptr) {
      double max_dev = 0.0;
      for (int i = 0; i <= horizon_; ++i) {
        const pnc::TrajectoryPoint p =
            obs_ptr->GetPointAtTime(pred_t0_ + i * dt_);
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

void ObstacleSelector::FillLeadFlags(Frame* const frame,
                                     const std::string& id,
                                     std::vector<char>* const out) const {
  out->assign(horizon_ + 1, 0);
  const auto* const eudm_data = frame == nullptr ? nullptr : frame->eudm_data();
  if (eudm_data == nullptr) {
    return;
  }
  // 取所有候选的并集：是否前车由路况决定，不应随候选纵向激进程度变化。备份轨迹
  // 不计入，急刹时仍需保留横向约束。
  for (int f = 0; f < eudm_data->opt_future_size(); ++f) {
    for (const auto& scenario : eudm_data->opt_future(f).realized_scenarios()) {
      double t0 = 0.0;
      if (!EudmTimeOrigin(&scenario, &t0)) {
        continue;
      }
      const EudmTrajectory* const traj =
          FindEudmTrajectory(&scenario, id, t0 + horizon_ * dt_);
      if (traj == nullptr) {
        continue;
      }
      for (int i = 0; i <= horizon_; ++i) {
        if ((*out)[i] == 0 && SampleEudmIsLead(*traj, t0 + i * dt_)) {
          (*out)[i] = 1;
        }
      }
    }
  }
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
  // 碰撞多边形在以障碍物原点为心、两者外接半径之和为半径的圆内；√2 是
  // SignedDistance 作为距离下界的最坏比值。occ 余量更小，对其同样保守。
  const double v = X_ref[0](3);
  const double reach =
      EgoCollisionReach(truck_config_,
                        SpeedDependentLonMargin(config_.constraint_config(), v),
                        SpeedDependentLatMargin(config_.constraint_config(), v,
                                                obs.vulnerable(),
                                                obs.large())) +
      obs.circumradius + M_SQRT2 * conflict_range;
  const double reach_sq = reach * reach;
  const int last = std::min(horizon_, obs.last_step);
  for (int i = 0; i <= last; ++i) {
    if ((obs.prediction[i].head<2>() - X_ref[i].head<2>()).squaredNorm() <
        reach_sq) {
      return true;
    }
  }
  return false;
}

}  // namespace planning
}  // namespace deepway
