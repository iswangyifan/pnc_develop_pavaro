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
#include <unordered_set>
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

std::vector<pnc::Vec2d> ObstacleSelector::ToVec2d(
    const std::vector<PolyPoint>& pts) {
  std::vector<pnc::Vec2d> out;
  out.reserve(pts.size());
  for (const auto& p : pts) {
    out.emplace_back(p.x(), p.y());
  }
  return out;
}

// occ 的本体轮廓：直接取感知发来的原始多边形，不用分解出的叶子 OBB——叶子只
// 覆盖物体的一部分，而且是对多边形的有损拟合。上游保证凸，这里仍走一遍
// is_convex/ComputeConvexHull：不花钱，既是守卫，又顺手抹掉近共线点。
// 原点取轮廓重心，pose 的航向取 0，与"轮廓已在世界系"自洽。
bool ObstacleSelector::OccBodyOutline(const Obstacle& obs,
                                      std::vector<PolyPoint>* const local,
                                      State* const pose) {
  std::vector<pnc::Vec2d> pts;
  const auto& ring = obs.original_occ_polygon().outer();
  pts.reserve(ring.size());
  for (const auto& p : ring) {
    pts.emplace_back(p.x(), p.y());
  }
  // boost 的环是闭合的，末点与首点重合，去掉免得算出零面积边
  if (pts.size() >= 2 && pts.front().DistanceTo(pts.back()) < 1e-9) {
    pts.pop_back();
  }
  pnc::Polygon2d poly(pts);
  if (poly.num_of_corners() < 3 ||
      (!poly.is_convex() && !poly.ComputeConvexHull())) {
    return false;
  }
  PolyPoint center(0.0, 0.0);
  for (const auto& c : poly.corners()) {
    center += PolyPoint(c.x(), c.y());
  }
  center /= static_cast<double>(poly.num_of_corners());
  local->clear();
  local->reserve(poly.num_of_corners());
  for (const auto& c : poly.corners()) {
    local->emplace_back(c.x() - center.x(), c.y() - center.y());
  }
  *pose = State(center.x(), center.y(), 0.0, 0.0);
  return true;
}

State ObstacleSelector::RawPredictionAt(const Obstacle& obs, const double t,
                                        const double dt, const double pred_end,
                                        const State* const prev) {
  State state;
  if (t > pred_end && prev != nullptr) {
    // 预测比 horizon 短：末点之后按末点速度匀速外推。直接用 GetPointAtTime
    // 会把车钉在末点，自车得去追一辆早就开走的车，尾段凭空多一堵墙。
    // 静态障碍物 v=0，外推即原地不动，行为不变。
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

bool ObstacleSelector::NoSeparatingLane(Frame* const frame) {
  if (frame->ego_lane_id().empty() || frame->ego_lane_departs_leader()) {
    return true;
  }
  const auto ego_ref = frame->FindReferenceLineInfoById(frame->ego_lane_id());
  if (ego_ref == nullptr) {
    return true;
  }
  // 和 lane_decider 同一个阈值。变道途中 Frame 在 2.7 m 内保持原车道，按
  // 半个车道宽判会在变道中途来回翻；超过这个距离还选它，说明不在任何车道里。
  constexpr double kOffLaneDist = 3.5;  // m
  const auto& p = frame->planning_start_point().path_point();
  pnc::SLPoint sl;
  return ego_ref->reference_line().XYToSL(pnc::Vec2d(p.x(), p.y()), &sl) &&
         std::abs(sl.l()) > kOffLaneDist;
}

bool ObstacleSelector::UseShortPrediction(
    const ReferenceLineInfo& ref_line_info, const Obstacle& obs,
    const State& ego, const bool no_lane) {
  // 约两个半车道，按中心横向距离算
  constexpr double kFarLateralDist = 9.0;  // m
  pnc::SLPoint ego_sl;
  if (!ref_line_info.reference_line().XYToSL(pnc::Vec2d(ego(0), ego(1)),
                                             &ego_sl)) {
    return false;
  }
  // 无车道线时没有车道把两车隔开，贴着挂车并行的车不算后方车，按挂车尾判。
  const double rear_s =
      no_lane
          ? ego_sl.s() - MaxRearReach(pnc::TruckConfigProvider::GetConfig())
          : ego_sl.s();
  const SLBoundary& sl = obs.sl_boundary();
  const double obs_l = 0.5 * (sl.start_l() + sl.end_l());
  return sl.end_s() < rear_s ||
         std::abs(obs_l - ego_sl.l()) > kFarLateralDist;
}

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
  // 关掉就用感知的原始预测。推演照查不误：后方目标放行和车道线约束还得靠它。
  const bool use_eudm_pred = config_.constraint_config().use_eudm_prediction();
  const auto& obstacles =
      reference_line_info->path_decision()->obstacles().Items();
  double ego_start_s = reference_line_info->tractor_sl_boundary().start_s();
  // 无车道线时后方车按挂车尾判，理由同 UseShortPrediction。
  const bool no_lane = NoSeparatingLane(frame);
  double behind_s = ego_start_s;
  pnc::SLPoint ego_rear_sl;
  if (no_lane && reference_line_info->reference_line().XYToSL(
                     pnc::Vec2d(X_ref[0](0), X_ref[0](1)), &ego_rear_sl)) {
    behind_s = ego_rear_sl.s() - MaxRearReach(truck_config_);
  }
  SLBoundary leader_sl;
  bool has_leader_sl = false;
  const auto* lead_vehicle = LeadVehicle::Instance();
  if (lead_vehicle != nullptr && lead_vehicle->is_valided() &&
      lead_vehicle->obstacle_ptr() != nullptr) {
    has_leader_sl = reference_line_info->reference_line().GetSLBoundary(
        lead_vehicle->obstacle_ptr()->bounding_box(), &leader_sl);
  }
  // 同一个 occ 切出的每个叶子 OBB 都是一个独立障碍物，且各带一份完整原始
  // 多边形。约束用原始多边形，所以每个 occ 只取一次。
  std::unordered_set<int> seen_occ;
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

      // if (internal_->planning_status().scenario_status().scenario_type() !=
      //     pnc::ScenarioType::PLATOON_TOLL_GATE) {
      //   continue;
      // }

      if (frame->planning_start_point().v() > 30.0 / 3.6) {
        continue;
      }
      
      // 取哪个叶子都一样：属性全部继承自同一个父 occ
      if (!seen_occ.insert(obs_ptr->occ_obb().occ_obstacle_id).second) {
        continue;
      }
      use_occ_polygon = OccBodyOutline(*obs_ptr, &occ_local, &occ_pose);
      // ADEBUG << "obstacle[" << obs_ptr->id() << "] is occ, use_occ_polygon: "
      //        << use_occ_polygon << ", pose: " << occ_pose.transpose();
    }

    SLBoundary sl_boundary = obs_ptr->sl_boundary();
    // 叶子 OBB 的 SL 只是物体的一部分，下面几道基于 SL 的过滤会按错的范围判
    if (use_occ_polygon &&
        !reference_line_info->reference_line().GetSLBoundary(
            ToVec2d(PlaceOutline(occ_local, occ_pose(0), occ_pose(1), 0.0)),
            &sl_boundary)) {
      continue;
    }

    // 后方障碍物只有拿得到 EUDM 交互推演时才进约束
    const EudmTrajectory* eudm_traj = FindEudmPrediction(obs_ptr);
    const bool is_behind_ego = sl_boundary.end_s() < behind_s;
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
    // 横向压着自车车身的后车只能是跟车：车距归它自己管，它也挤不到自车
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
    // ADEBUG << "obstacle[" << obs_ptr->id()
    //        << "], has_follow: " << obs_ptr->longitudinal_decision().has_follow()
    //        << ", has_stop: " << obs_ptr->longitudinal_decision().has_stop()
    //        << ", has_ignore: " << obs_ptr->longitudinal_decision().has_ignore();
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

    if (use_occ_polygon) {
      obs.body_local = std::move(occ_local);
    } else {
      double obst_length = obs_ptr->perception_obstacle().length();
      double obst_width = obs_ptr->perception_obstacle().width();
      if (obs_ptr->perception_obstacle().type() ==
          pnc::PerceptionObstacle::VEHICLE) {
        obst_length = std::max(obst_length, kMinVehicleLength);
        obst_width = std::max(obst_width, kMinVehicleWidth);
      }
      // 感知给的是盒子，在这里就转成多边形，往下不再有盒子这个概念
      obs.body_local =
          BuildBoxCorners(0.0, 0.0, 0.0, 0.5 * obst_length, 0.5 * obst_width);
    }
    // 规范化一次，之后每步摆放只需补一次 RotateToBottomStart，Minkowski 热路径
    // 不再重复去重和定绕向。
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
    const bool short_pred = UseShortPrediction(*reference_line_info, *obs_ptr,
                                               X_ref[0], no_lane);
    // 无车道线时和自车车身纵向有重叠的并排车，用原始预测并取满整个时域。EUDM
    // 推演假设它会让自车并进去，可它就在旁边，让不出来；预测只取一段，后面没
    // 有墙，种子就带着轨迹并过去。
    obs.alongside = no_lane && !short_pred &&
                    sl_boundary.start_s() <=
                        reference_line_info->tractor_sl_boundary().end_s();
    const double pred_time =
        obs.alongside ? horizon_ * dt_
        : short_pred  ? config_.constraint_config().rear_far_pred_time()
                      : config_.constraint_config().normal_pred_time();
    obs.last_step =
        std::min(horizon_, static_cast<int>(pred_time / dt_ + 1e-6));
    if (short_pred) {
      ADEBUG << "obstacle[" << obs_ptr->id()
             << "] is behind or far aside, prediction cut at step "
             << obs.last_step;
    }
    const bool eudm_pred =
        use_eudm_pred && eudm_traj != nullptr && !obs.alongside;
    if (obs.alongside) {
      ADEBUG << "obstacle[" << obs_ptr->id()
             << "] is alongside ego without lanes, use raw prediction";
    }
    // 预测末点时刻：GetPointAtTime 超出末点会返回末点本身，读它的
    // relative_time 就拿到有效长度，预测长过 horizon 时正好等于 horizon
    const double pred_end =
        obs_ptr->GetPointAtTime(horizon_ * dt_).relative_time();
    for (int i = 0; i <= horizon_; ++i) {
      const double t = i * dt_;
      State pred_state;
      if (eudm_pred &&
          InterpolateEudmState(*eudm_traj, eudm_t0_ + t, &pred_state)) {
        obs.prediction.emplace_back(pred_state);
        continue;
      }
      obs.prediction.emplace_back(RawPredictionAt(
          *obs_ptr, t, dt_, pred_end,
          obs.prediction.empty() ? nullptr : &obs.prediction.back()));
    }
    if (obs.alongside) {
      PreferStraightNearTerm(*obs_ptr, X_ref, &obs.prediction);
    }

    // EUDM 推演与原始预测的偏差
    if (eudm_pred) {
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

void ObstacleSelector::PreferStraightNearTerm(
    const Obstacle& obs, const std::vector<State>& X_ref,
    std::vector<State>* const prediction) const {
  // 再往后直线外推和实际偏得多，交还给预测
  constexpr double kStraightTime = 2.0;  // s
  if (prediction->empty()) {
    return;
  }
  // 起点取预测第 0 步，和预测接得上；方向和速度取感知的
  const Position p0 = prediction->front().head<2>();
  const double heading = obs.perception_obstacle().heading();
  const double v = obs.speed();
  const Position dir(std::cos(heading), std::sin(heading));
  const int last =
      std::min({horizon_, static_cast<int>(prediction->size()) - 1,
                static_cast<int>(kStraightTime / dt_ + 1e-6)});
  int replaced = 0;
  for (int i = 1; i <= last; ++i) {
    const Position p_line = p0 + v * i * dt_ * dir;
    const Position n_ref(-std::sin(X_ref[i](2)), std::cos(X_ref[i](2)));
    State& pred = (*prediction)[i];
    if (std::abs(n_ref.dot(p_line - X_ref[i].head<2>())) <
        std::abs(n_ref.dot(pred.head<2>() - X_ref[i].head<2>()))) {
      pred << p_line(0), p_line(1), heading, v;
      ++replaced;
    }
  }
  if (replaced > 0) {
    ADEBUG << "[MultiCandiOpt] obst " << obs.id()
           << " straight line is closer than prediction on " << replaced
           << "/" << last << " steps";
  }
}

void ObstacleSelector::FillLeadFlags(Frame* const frame,
                                     const std::string& id,
                                     std::vector<char>* const out) const {
  out->assign(horizon_ + 1, 0);
  const auto* const eudm_data = frame == nullptr ? nullptr : frame->eudm_data();
  if (eudm_data == nullptr) {
    return;
  }
  // 取并集而不只看本候选：是不是前车由路况决定，不该随候选的纵向激进度翻转
  // （实测同一帧三个候选给出 60/0/48）。备份轨迹不算，急刹时横向约束要留着。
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
  // 碰撞多边形含在以障碍物位姿原点为心、两者外接半径之和为半径的圆内。√2 是
  // SignedDistance 作为真实距离下界的最坏比值（最近特征为顶点）。
  // occ 用的余量（1.0/0.2）恒小于这里的速度相关余量，所以对 occ 也是保守的。
  const double v = X_ref[0](3);
  const double reach =
      EgoCollisionReach(truck_config_,
                        SpeedDependentLonMargin(config_.constraint_config(), v),
                        SpeedDependentLatMargin(config_.constraint_config(), v)) +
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
