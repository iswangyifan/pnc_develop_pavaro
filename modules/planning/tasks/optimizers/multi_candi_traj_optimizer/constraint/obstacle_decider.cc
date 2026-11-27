/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/obstacle_decider.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/constraint_params.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/ego_geometry.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/obstacle_walls.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/math/math_utils.h"

#include <cmath>
#include <algorithm>
#include <limits>

namespace deepway {
namespace planning {
namespace {

// 挤压车按当前横速超过此时间仍贴不上的，不算切入（L4-39426）
constexpr double kClosingContactTime = 5.0;  // s
// 将切入的挤压车贴上时，自车至少保留的跟车时距（L4-39551）
constexpr double kClosingHeadway = 0.5;  // s
// 车尾领先且比自车快的车，此时间内未被追上则不避让也不制动
constexpr double kAheadCheckTime = 3.0;  // s
// 并排或后方车辆快于自车此值、且在此时间内能到车头前方时，余量不足则让其先行，
// 不为退到其后方而制动（L4-38702、L4-39846）。
constexpr double kFasterPassMinDv = 1.0;  // m/s
constexpr double kFasterPassTime = 5.0;   // s
// 正被超的慢车：慢于自车至少此值，且横向净距不小于最低净距（上一帧已判时用
// 保持门槛，防止在门槛附近来回切）才守位超过去（L4-43359）
constexpr double kSlowOvertakeMinDv = 1.0;    // m/s
constexpr double kSlowOvertakeMinGap = 1.0;   // m
constexpr double kSlowOvertakeKeepGap = 0.9;  // m
// 种子朝其横移超过此值即视为靠近，照常让行
constexpr double kSeedTowardTol = 0.2;  // m
// 压在种子路径上、慢于此值、种子停下前越不过的目标：停到其后方，不绕（L4-43068）
constexpr double kStoppedInPathSpeed = 1.0;  // m/s

// 判定参考轨迹与障碍物是否冲突的死区
constexpr double kConflictDeadBand = 0.05;  // m

// 余量冲突的去抖门槛，少于此步数视为预测噪声
constexpr int kMinConflictSteps = 5;

// 冲突晚于此时间出现且当前不在自车路径上的，不为其避让：远端预测不可靠，
// 逼近后逐帧重判。
constexpr double kFarConflictTime = 2.5;  // s
// 冲突在此时间到 kFarConflictTime 之间的，须确认正向参考线横移才算切入，否则
// 按远端处理。
constexpr double kCutInConfirmTime = 2.0;  // s

// 刚出现的运动目标前几帧只信近端预测，冲突晚于此时间的先观察（L4-42536）
constexpr int kNewTrackFrames = 3;
constexpr double kNewTrackTrustTime = 1.0;  // s

// 预测中车身侵入参考线不足此深度视为噪声，不按切入减速
constexpr double kCutInMinDepth = 0.2;  // m

// 横穿判定：速度下限；与参考线切向的夹角在 [min, 180° - min] 内。
constexpr double kCrossingMinSpeed = 0.5;         // m/s
constexpr double kCrossingMinAngle = M_PI / 6.0;  // rad

}  // namespace

void ObstacleDecider::Init(const MultiCandiTrajOptimizerConfig& config,
                           const double brake_jerk, const double max_decel) {
  truck_config_ = pnc::TruckConfigProvider::GetConfig();
  config_ = config;
  horizon_ = config_.horizon();
  dt_ = config_.time_step();
  brake_jerk_ = brake_jerk;
  max_decel_ = max_decel;
}

void ObstacleDecider::PrepareBrakeProfiles(const double v0, const double a0) {
  const auto steps_to_stop = [&](const double decel) {
    const double ramp =
        std::isfinite(brake_jerk_) ? (std::max(a0, 0.0) + decel) / -brake_jerk_
                                   : 0.0;
    return horizon_ + static_cast<int>(std::ceil((v0 / decel + ramp) / dt_));
  };
  std::vector<double> acc;
  BrakeProfile(v0, a0, kLonDecelLimit, steps_to_stop(kLonDecelLimit), &acc,
               &brake_s_, &brake_v_);
  BrakeProfile(v0, a0, max_decel_, steps_to_stop(max_decel_), &acc,
               &brake_s_full_, &brake_v_full_);
}

void ObstacleDecider::BrakeProfile(const double v0, const double a0,
                                        const double decel, const int n,
                                        std::vector<double>* const acc,
                                        std::vector<double>* const s,
                                        std::vector<double>* const v) const {
  acc->assign(n, 0.0);
  s->assign(n + 1, 0.0);
  if (v != nullptr) {
    v->assign(n + 1, 0.0);
  }
  double vk = std::max(0.0, v0);
  // 已强于 -decel 的按 -decel 计
  double a = std::max(a0, -decel);
  for (int k = 0; k < n; ++k) {
    if (v != nullptr) {
      (*v)[k] = vk;
    }
    a = std::max(a + brake_jerk_ * dt_, -decel);
    // 最后一步只减到 0
    const double ak = std::max(a, -vk / dt_);
    (*acc)[k] = ak;
    (*s)[k + 1] = (*s)[k] + vk * dt_ + 0.5 * ak * dt_ * dt_;
    vk = std::max(0.0, vk + ak * dt_);
  }
  if (v != nullptr) {
    (*v)[n] = vk;
  }
}

void ObstacleDecider::CutInSteps(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const ConstraintObstacle& obs, int* const entry, int* const deep) const {
  *entry = -1;
  *deep = -1;
  if (reference_line_info == nullptr || obs.obstacle_ptr == nullptr) {
    return;
  }
  // 横向进程用感知原始预测：EUDM 协同推演中切入车被减速，横向也随之滞后
  const double half_width = 0.5 * truck_config_.tractor_config().width();
  const auto& ref_line = reference_line_info->reference_line();
  pnc::PathPoint pose;
  double s = 0.0;
  double edge_l = 0.0;
  const int last = std::min(horizon_, obs.last_step);
  for (int i = 1; i <= last; ++i) {
    if (!RawEdgeL(ref_line, obs, i, &pose, &s, &edge_l) ||
        edge_l >= half_width) {
      continue;
    }
    if (*entry < 0) {
      *entry = i;
    }
    if (edge_l <= half_width - kCutInMinDepth) {
      *deep = i;
      return;
    }
  }
}

int ObstacleDecider::CrossingStep(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const ConstraintObstacle& obs) const {
  if (reference_line_info == nullptr || obs.obstacle_ptr == nullptr ||
      std::abs(obs.obstacle_ptr->speed()) < kCrossingMinSpeed) {
    return -1;
  }
  const double half_width = 0.5 * truck_config_.tractor_config().width();
  const auto& ref_line = reference_line_info->reference_line();
  pnc::PathPoint pose;
  double s = 0.0;
  double edge_l = 0.0;
  // 已在走廊内的也算：锥桶按速度排除，同车道前车按夹角排除
  const int last = std::min(horizon_, obs.last_step);
  for (int i = 0; i <= last; ++i) {
    if (!RawEdgeL(ref_line, obs, i, &pose, &s, &edge_l) ||
        edge_l >= half_width) {
      continue;
    }
    // 夹角按该处参考线切向计算，转弯时同向车相对自车航向的夹角也大
    const double angle = std::abs(
        pnc::AngleDiff(ref_line.GetReferencePoint(s).theta(), pose.theta()));
    const bool crossing =
        angle >= kCrossingMinAngle && angle <= M_PI - kCrossingMinAngle;
    ADEBUG << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id()
           << " enters the reference at step " << i << ", angle="
           << angle * 180.0 / M_PI << "deg -> "
           << (crossing ? "crossing" : "not crossing");
    return crossing ? i : -1;
  }
  return -1;
}

bool ObstacleDecider::RawEdgeL(const ReferenceLine& ref_line,
                                    const ConstraintObstacle& obs,
                                    const int step, pnc::PathPoint* const pose,
                                    double* const s,
                                    double* const edge_l) const {
  *pose = obs.obstacle_ptr->GetPointAtTime(ctx_.pred_t0 + step * dt_)
              .path_point();
  std::vector<pnc::Vec2d> corners;
  for (const auto& q : PlaceOutline(obs.body_local, pose->x(), pose->y(),
                                    pose->theta())) {
    corners.emplace_back(q.x(), q.y());
  }
  SLBoundary sl;
  if (!ref_line.GetSLBoundary(corners, &sl)) {
    return false;
  }
  *s = 0.5 * (sl.start_s() + sl.end_s());
  // 骑在参考线上时两侧 l 异号，横向距离按 0 算。
  *edge_l = (sl.start_l() <= 0.0 && sl.end_l() >= 0.0)
                ? 0.0
                : std::min(std::abs(sl.start_l()), std::abs(sl.end_l()));
  return true;
}

double ObstacleDecider::LonGapAt(const ConstraintObstacle& obs,
                                      const std::vector<State>& X_ref,
                                      const int step) const {
  const auto& geo = *ctx_.ego_geo;
  if (static_cast<int>(geo.size()) <= step || geo[step].empty()) {
    return -std::numeric_limits<double>::infinity();
  }
  // 车头到目标近端的纵向间距，即 geo_polys 的后沿；远处的步可能被剪枝，故不直接
  // 读取。
  const State& o = obs.prediction[step];
  const Position t(std::cos(X_ref[step](2)), std::sin(X_ref[step](2)));
  double obs_min = std::numeric_limits<double>::infinity();
  for (const auto& q : PlaceOutline(obs.body_local, o(0), o(1), o(2))) {
    obs_min = std::min(obs_min, t.dot(q));
  }
  double ego_min = std::numeric_limits<double>::infinity();
  for (const auto& e : geo[step]) {
    ego_min = std::min(ego_min, t.dot(e));
  }
  return obs_min + ego_min - t.dot(X_ref[step].head<2>());
}

ObstacleDecider::ObsKinematics ObstacleDecider::Kinematics(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const ConstraintObstacle& obs, const std::vector<State>& X_ref) const {
  ObsKinematics kin;
  kin.lon_gap.resize(horizon_ + 1);
  for (int i = 0; i <= horizon_; ++i) {
    kin.lon_gap[i] = LonGapAt(obs, X_ref, i);
  }
  // 速度差取当前纵向分量，不按冲突步：种子减速后慢车也会显得更快（L4-41839）
  const State& o = obs.prediction[0];
  kin.dv = o(3) * std::cos(o(2) - X_ref[0](2)) - X_ref[0](3);
  kin.lat_gap = LateralGapAtStart(obs, X_ref[0]);
  kin.lon_margin =
      SpeedDependentLonMargin(config_.constraint_config(), X_ref[0](3));
  if (closing_ != nullptr) {
    const auto it = closing_->find(obs.obstacle_ptr->id());
    kin.closing_speed = it == closing_->end() ? 0.0 : it->second;
  }
  if (approaching_ != nullptr && reference_line_info != nullptr) {
    const auto it = approaching_->find(
        ApproachKey(reference_line_info->reference_line().id(),
                    obs.obstacle_ptr->id()));
    kin.approach_speed = it == approaching_->end() ? 0.0 : it->second;
  }
  return kin;
}

double ObstacleDecider::TrustTime(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const ConstraintObstacle& obs, const ObsKinematics& kin) const {
  // 挤压车、静止目标和当前已在自车路径上的，全程可信（L4-38731）
  if (obs.treatment.squeeze || ObstacleWalls::IsStationary(obs) || kin.lat_gap <= 0.0) {
    return std::numeric_limits<double>::infinity();
  }
  // 有车道线且未确认向参考线横移的，沿地图弯入的预测常不可靠，缩短可信时长
  // （L4-38811）。
  if (approaching_ != nullptr && frame != nullptr &&
      !frame->ego_lane_id().empty() && reference_line_info != nullptr &&
      kin.approach_speed <= 0.0) {
    return kCutInConfirmTime;
  }
  return kFarConflictTime;
}

bool ObstacleDecider::StaysAhead(const ObsKinematics& kin) const {
  // 至少领先一个纵向余量，仅领先零点几米斜向挤入的仍需处理（L4-38629）
  if (!(kin.lon_gap[0] > kin.lon_margin) || kin.dv <= 0.0) {
    return false;
  }
  // 预测中减速并被自车追上的不算
  const int last = std::min(horizon_, static_cast<int>(kAheadCheckTime / dt_));
  for (int i = 1; i <= last; ++i) {
    if (!(kin.lon_gap[i] > kin.lon_margin)) {
      return false;
    }
  }
  return true;
}

int ObstacleDecider::PassAheadStep(const ObsKinematics& kin) const {
  const int last = std::min(horizon_, static_cast<int>(kFasterPassTime / dt_));
  for (int i = 1; i <= last; ++i) {
    if (kin.lon_gap[i] > kin.lon_margin) {
      return i;
    }
  }
  return -1;
}

bool ObstacleDecider::IsClosingCutIn(const ConstraintObstacle& obs,
                                          const ObsKinematics& kin,
                                          int* const contact_step) const {
  *contact_step = 1;
  if (kin.closing_speed <= 0.0) {
    return false;
  }
  // 按当前横速贴到车身前，无需自车制动即完全到车头前方，才算切入；速度相近的
  // 并排车仍按余量避让。车距按当前车速外推，不按种子（种子减速会使其显得领先）。
  const double lat_gap = std::max(0.0, kin.lat_gap);
  const double t_in = lat_gap / kin.closing_speed;
  const double gap = kin.lon_gap[0] + kin.dv * t_in;
  *contact_step = pnc::Clamp(static_cast<int>(std::ceil(t_in / dt_)), 1,
                             horizon_);
  ADEBUG << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id()
         << " closes in at " << kin.closing_speed << "m/s, lat_gap=" << lat_gap
         << "m, lon_gap=" << kin.lon_gap[0] << "m, dv=" << kin.dv
         << "m/s, gap in " << t_in << "s=" << gap << "m, wall from step "
         << *contact_step;
  return t_in <= kClosingContactTime && gap >= 0.0;
}

bool ObstacleDecider::IsStoppedInPath(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const ConstraintObstacle& obs, const std::vector<State>& X_ref,
    const ObsKinematics& kin, const SLBoundary& obs_sl, const int step) const {
  if (std::abs(obs.prediction[0](3)) >= kStoppedInPathSpeed ||
      X_ref.back()(3) >= kStationarySpeed || !(kin.lon_gap[0] > 0.0)) {
    return false;
  }
  // 种子停住时车头还没过它的中部
  const State& o = obs.prediction[horizon_];
  const Position t(std::cos(X_ref[horizon_](2)), std::sin(X_ref[horizon_](2)));
  double obs_min = std::numeric_limits<double>::infinity();
  for (const auto& q : PlaceOutline(obs.body_local, o(0), o(1), o(2))) {
    obs_min = std::min(obs_min, t.dot(q));
  }
  const double gap_to_center =
      kin.lon_gap[horizon_] + t.dot(o.head<2>()) - obs_min;
  if (!std::isfinite(gap_to_center) || gap_to_center < 0.0) {
    return false;
  }
  // 车身横跨种子在冲突步的位置
  pnc::SLPoint seed_sl;
  if (!reference_line_info->reference_line().XYToSL(
          pnc::Vec2d(X_ref[step](0), X_ref[step](1)), &seed_sl)) {
    return false;
  }
  return obs_sl.start_l() < seed_sl.l() && seed_sl.l() < obs_sl.end_l();
}

bool ObstacleDecider::IsSlowOvertake(const ConstraintObstacle& obs,
                                          const ObsKinematics& kin,
                                          const int entry_step) const {
  if (obs.vulnerable() || ObstacleWalls::IsStationary(obs) ||
      std::abs(kin.dv) < kSlowOvertakeMinDv ||
      kin.closing_speed > 0.0 || kin.approach_speed > 0.0 || entry_step >= 0) {
    return false;
  }
  const bool held = prev_slow_overtakers_ != nullptr &&
                    prev_slow_overtakers_->count(obs.obstacle_ptr->id()) > 0;
  return kin.lat_gap >= (held ? kSlowOvertakeKeepGap : kSlowOvertakeMinGap);
}

double ObstacleDecider::SideClosingSpeed(const ConstraintObstacle& obs,
                                              const ObsKinematics& kin,
                                              const State& x0,
                                              const int side) {
  // 仅当它在绕行侧的另一侧时计入：车身相撞时可能换边
  const Position n0(-std::sin(x0(2)), std::cos(x0(2)));
  const Position to_obs = obs.prediction[0].head<2>() - x0.head<2>();
  return side * n0.dot(to_obs) < 0.0 ? kin.closing_speed : 0.0;
}

double ObstacleDecider::MinGapWhenBraking(const ObsKinematics& kin,
                                               const int step,
                                               const bool full_brake) const {
  const double lon_gap = kin.lon_gap[0];
  if (!std::isfinite(lon_gap)) {
    return lon_gap;
  }
  // 它保持此刻的纵向速度，自车按 jerk 刹车；车距在自车慢到它的车速时最小。
  // 只算到自车停住：停住以后是它走过来，出口验收也不查那几步。
  const std::vector<double>& bs = full_brake ? brake_s_full_ : brake_s_;
  const std::vector<double>& bv = full_brake ? brake_v_full_ : brake_v_;
  const double v_obs = kin.dv + bv[0];
  double gap = std::numeric_limits<double>::infinity();
  for (int i = std::max(0, step); i < static_cast<int>(bs.size()); ++i) {
    gap = std::min(gap, lon_gap + v_obs * i * dt_ - bs[i]);
    if (bv[i] <= std::max(v_obs, 0.0)) {
      break;
    }
  }
  return gap;
}

int ObstacleDecider::WorstConflictStep(
    const ConstraintObstacle& obs, const bool with_clearance,
    const std::vector<State>& X_ref, double* const worst_penetration,
    const std::vector<char>* const skip, int* const first_step,
    int* const conflict_steps) const {
  int worst_idx = -1;
  int first = -1;
  int count = 0;
  double worst = kConflictDeadBand;
  const bool has_skip =
      skip != nullptr && skip->size() == obs.geo_polys.size();
  // 从 i=1 起，i=0 为固定初始状态
  for (int i = 1; i <= horizon_; ++i) {
    if (has_skip && (*skip)[i] != 0) {
      continue;
    }
    const Position p = X_ref[i].head<2>();
    const double penetration =
        with_clearance ? -InflatedPoly(obs, i).SignedDistance(p)
                       : -SignedDistance(obs.geo_polys[i], p);
    if (penetration <= kConflictDeadBand) {
      continue;
    }
    ++count;
    if (first < 0) {
      first = i;
    }
    if (penetration > worst) {
      worst = penetration;
      worst_idx = i;
    }
  }
  if (first_step != nullptr) {
    *first_step = first;
  }
  if (conflict_steps != nullptr) {
    *conflict_steps = count;
  }
  if (worst_idx < 0) {
    return -1;
  }
  *worst_penetration = worst;
  return worst_idx;
}

int ObstacleDecider::SeedOverlapStep(
    const ConstraintObstacle& obs, const std::vector<State>& X_ref) const {
  // 死区内的重叠也计入，避免输出多出几厘米即被拒
  for (int i = 1; i <= horizon_; ++i) {
    if (obs.geo_polys[i].valid &&
        SignedDistance(obs.geo_polys[i], X_ref[i].head<2>()) < 0.0) {
      return i;
    }
  }
  return -1;
}

bool ObstacleDecider::SeedMovesToward(const std::vector<State>& X_ref,
                                           const int step, const int dir,
                                           const ReferenceLine* const lane) {
  const Position n0(-std::sin(X_ref[0](2)), std::cos(X_ref[0](2)));
  pnc::SLPoint sl0;
  const bool on_lane =
      lane != nullptr &&
      lane->XYToSL(pnc::Vec2d(X_ref[0](0), X_ref[0](1)), &sl0);
  for (int i = 1; i <= step; ++i) {
    pnc::SLPoint sl;
    const double shift =
        on_lane && lane->XYToSL(pnc::Vec2d(X_ref[i](0), X_ref[i](1)), &sl)
            ? sl.l() - sl0.l()
            : n0.dot(X_ref[i].head<2>() - X_ref[0].head<2>());
    if (dir * shift > kSeedTowardTol) {
      return true;
    }
  }
  return false;
}

double ObstacleDecider::LateralGapAtStart(const ConstraintObstacle& obs,
                                               const State& x0) const {
  const Position n0(-std::sin(x0(2)), std::cos(x0(2)));
  double lo = std::numeric_limits<double>::infinity();
  double hi = -std::numeric_limits<double>::infinity();
  for (const auto& q : PlaceOutline(obs.body_local, obs.prediction[0](0),
                                    obs.prediction[0](1),
                                    obs.prediction[0](2))) {
    const double l = n0.dot(q - x0.head<2>());
    lo = std::min(lo, l);
    hi = std::max(hi, l);
  }
  const double half_width = 0.5 * truck_config_.tractor_config().width();
  return std::max(lo - half_width, -hi - half_width);
}

ObstacleTreatment ObstacleDecider::DecideTreatment(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const ConstraintObstacle& obs, const std::vector<State>& X_ref,
    const Eigen::MatrixXd& tx_ref, const Eigen::MatrixXd& ty_ref) const {
  using Action = ObstacleTreatment::Action;
  using Reason = ObstacleTreatment::Reason;
  ObstacleTreatment out;
  out.squeeze = obs.treatment.squeeze;

  // 只量车身多边形的实际重叠，车身冲突不设时长门槛
  double worst_penetration = kConflictDeadBand;
  int worst_idx =
      WorstConflictStep(obs, false, X_ref, &worst_penetration, nullptr,
                        &out.first_step, &out.conflict_steps);

  // 车身不冲突时再看横向余量：足够则不处理，不足则横向避让
  const bool body_conflict = worst_idx >= 0;
  double crowding = kConflictDeadBand;
  if (!body_conflict) {
    // 跟随前车时余量不足只是跟车距离不够，交给纵向，不做横向避让
    std::vector<char> skip(obs.is_lead.size(), 0);
    for (int i = 1; i <= horizon_; ++i) {
      if (obs.is_lead[i] != 0 && obs.geo_polys[i].valid &&
          LonGapAt(obs, X_ref, i) > 0.0) {
        skip[i] = 1;
      }
    }
    worst_idx =
        WorstConflictStep(obs, true, X_ref, &crowding, &skip,
                          &out.first_step, &out.conflict_steps);
    if (worst_idx < 0) {
      return out;
    }
  }
  out.worst_step = worst_idx;
  out.depth = body_conflict ? worst_penetration : crowding;

  // 刚出现的目标速度常不准，远端冲突先观察几帧，近端照常处理
  if (!out.squeeze && out.first_step * dt_ >= kNewTrackTrustTime &&
      IsNewTrack(obs)) {
    out.reason = Reason::kNewTrack;
    out.seed_overlap_step = SeedOverlapStep(obs, X_ref);
    return out;
  }

  const ObsKinematics kin = Kinematics(reference_line_info, obs, X_ref);

  // 车尾领先超过纵向余量、比自车快且前 3 s 不被追上：并入后在前方，不避让也不
  // 制动，入道后按前车跟随（L4-39426、L4-39408）。
  if (!body_conflict && StaysAhead(kin)) {
    out.squeeze = false;
    out.reason = Reason::kAheadFaster;
    return out;
  }

  // 横穿目标不绕行，刹得住则停车等待，刹不住再考虑横向
  const int cross_step = CrossingStep(reference_line_info, obs);
  if (cross_step >= 0) {
    // 停车求解可用最大减速度，按此能力判断
    const double gap = MinGapWhenBraking(kin, cross_step, true);
    ADEBUG << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id()
           << " crosses the reference at step " << cross_step
           << ", min gap braking=" << gap << "m -> "
           << (gap >= 0.0 ? "yield" : "too close to stop");
    if (gap >= 0.0) {
      out.action = Action::kStop;
      out.reason = Reason::kCrossing;
      return out;
    }
  }

  // 冲突起始步尚未到车头前方且比自车快，即从后方超车
  if (kin.lon_gap[out.first_step] <= 0.0) {
    out.dv = kin.dv;
    // 无车道线时后方超车不让：避让量无车道线限制，会持续把自车推向另一侧。车身
    // 冲突也一样，种子已重叠的步出口检查不据此判拒（L4-38285）。
    if (frame != nullptr && frame->ego_lane_id().empty() && out.dv > 0.0) {
      out.reason = Reason::kLanelessOvertaker;
      out.seed_overlap_step = SeedOverlapStep(obs, X_ref);
      return out;
    }
    out.faster = !obs.vulnerable() && out.dv >= kFasterPassMinDv;
  }

  // 车身不冲突、预测切入参考线的，远近按切入步判：余量冲突起始步随预测抖动，
  // 在门槛附近会逐帧切换（L4-38811）。
  int entry_step = -1;
  int deep_step = -1;
  if (!body_conflict) {
    CutInSteps(reference_line_info, obs, &entry_step, &deep_step);
  }
  const int conflict_step = std::max(out.first_step, entry_step);

  // 预测只信到 TrustTime，更晚的冲突不避让也不制动
  const double conflict_time = conflict_step * dt_;
  const double trust_time = TrustTime(frame, reference_line_info, obs, kin);
  if (conflict_time >= trust_time) {
    if (conflict_time < kFarConflictTime) {
      ADEBUG << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id()
             << " conflicts at step " << conflict_step
             << " but is not moving toward the reference, treat as far";
    }
    out.reason = Reason::kFarConflict;
    out.seed_overlap_step = SeedOverlapStep(obs, X_ref);
    return out;
  }

  bool cut_in = false;
  bool closing = false;
  int contact_step = 1;
  if (!body_conflict) {
    if (out.conflict_steps < kMinConflictSteps) {
      // 避让量由墙的可达上限限制，不因来不及而整体放弃
      out.reason = Reason::kBriefCrowding;
      return out;
    }
    closing = out.squeeze && IsClosingCutIn(obs, kin, &contact_step);
    // 切入自车路径的目标横向无法避开，交给纵向减速；切入浅的仍按余量冲突避让
    if (entry_step >= 0) {
      const double gap = deep_step >= 0
                             ? MinGapWhenBraking(kin, deep_step, false)
                             : -std::numeric_limits<double>::infinity();
      cut_in = gap >= 0.0;
      ADEBUG << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id()
             << " cuts into the reference at step " << entry_step << ", "
             << kCutInMinDepth << "m deep at step " << deep_step
             << ", min gap braking=" << gap << "m -> "
             << (deep_step < 0 ? "shallow, lateral"
                 : cut_in      ? "longitudinal"
                               : "too close, lateral");
    }
  }

  const Position ref_pt = X_ref[worst_idx].head<2>();
  const State& obs_state = obs.prediction[worst_idx];
  const Position obs_center = obs_state.head<2>();
  const Position ref_to_obs = obs_center - ref_pt;
  const double cross_val = tx_ref(0, worst_idx) * ref_to_obs(1) -
                           ty_ref(0, worst_idx) * ref_to_obs(0);
  out.side = cross_val > 0 ? -1 : 1;
  out.reason = body_conflict ? Reason::kBodyConflict : Reason::kMarginConflict;
  // 挤压车保持当前净距；挤压车和快车只用纯横向法向，纵向让行由纵向墙负责
  out.lat.hold = out.squeeze;
  out.lat.pure = out.squeeze || out.faster;

  // 挤压车将切入：预测常为车道保持，补余量会把自车推向另一侧，改为减速让其进入
  // （L4-39285）。纵向墙从贴上那步建，届时领先不足才减速（L4-39551）。
  if (closing) {
    out.action = Action::kYield;
    out.reason = Reason::kClosingSqueeze;
    out.lon.from_step = contact_step;
    out.lon.any_side = true;
    // 碰撞多边形已含纵向余量，跟车时距只补超出的部分。
    out.lon.extra_gap = std::max(
        0.0, kClosingHeadway * std::max(0.0, X_ref[0](3)) - kin.lon_margin);
    out.lat.stay = true;
    return out;
  }

  // 种子不一定为其减速（EUDM 前车可能仍是领航车），自建纵向墙退到其后方，退到
  // 之前守在这一侧。墙从切入步建，晚切入的快车届时已领先（L4-39776）。
  if (cut_in) {
    out.action = Action::kYield;
    out.reason = Reason::kCutIn;
    out.lon.from_step = entry_step;
    return out;
  }

  // 横向范围取冲突时刻的值（切入目标此刻还在邻道）。取不到几何时，余量冲突照常
  // 避让，车身冲突交给纵向。
  const auto no_geometry = [&]() {
    if (body_conflict) {
      out.action = Action::kBlocked;
      out.reason = Reason::kNoGeometry;
      out.side = 0;
    } else {
      out.action = Action::kPass;
    }
    return out;
  };
  std::vector<pnc::Vec2d> corners;
  for (const auto& p : PlaceOutline(obs.body_local, obs_center(0),
                                    obs_center(1), obs_state(2))) {
    corners.emplace_back(p.x(), p.y());
  }
  SLBoundary sl_boundary;
  if (!reference_line_info->reference_line().GetSLBoundary(corners,
                                                           &sl_boundary)) {
    return no_geometry();
  }

  // 与路沿半平面共用同一套边界，避免选出无法实现的绕行侧
  if (!ctx_.road->ok(worst_idx)) {
    return no_geometry();
  }

  // 绕行需留舒适余量，不只留硬间距
  double margin =
      SpeedDependentLatMargin(config_.constraint_config(), X_ref[0](3),
                              obs.vulnerable(), obs.large());
  if (ObstacleWalls::IsStaticSmall(obs)) {
    margin = std::max(0.0, margin - kSmallLatMarginCut);
  }
  const double pass_half_width =
      0.5 * truck_config_.tractor_config().width() + margin;

  // 从障碍物某一侧过去，自车参考点需要到达的横向位置。
  const double need_l_left = sl_boundary.end_l() + pass_half_width;
  const double need_l_right = sl_boundary.start_l() - pass_half_width;
  ctx_.road->SideRange(worst_idx, out.squeeze, X_ref[worst_idx].head<2>(),
                       *ctx_.walls, &out.side_min, &out.side_max);
  const bool left_feasible = need_l_left <= out.side_max;
  const bool right_feasible = need_l_right >= out.side_min;

  // 仅余量冲突时不换边：车身本不冲突，换边需横穿它
  if (body_conflict) {
    if (out.side > 0 && !left_feasible && right_feasible) {
      out.side = -1;
    } else if (out.side < 0 && !right_feasible && left_feasible) {
      out.side = 1;
    }
  }
  out.need_l = out.side > 0 ? need_l_left : need_l_right;

  // 领航车停住时加塞车停在路径上：绕过去也只是停在它旁边，刹得住就停到其后方
  // （L4-43068）
  if (body_conflict && !out.squeeze && !out.faster &&
      IsStoppedInPath(reference_line_info, obs, X_ref, kin, sl_boundary,
                      worst_idx) &&
      MinGapWhenBraking(kin, out.first_step, true) >= 0.0) {
    out.action = Action::kStop;
    out.reason = Reason::kStoppedInPath;
    ADEBUG << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id()
           << " stops in the seed path, seed stops behind it -- stop";
    return out;
  }

  // 上限内留不出余量时守在这一侧，减速退到其后方；侧方静止目标车身不冲突时只
  // 横向避让，不制动。
  const bool side_feasible = out.side > 0 ? left_feasible : right_feasible;
  const auto ego_lane =
      side_feasible || !out.faster || body_conflict || frame == nullptr ||
              frame->ego_lane_id().empty()
          ? nullptr
          : frame->FindReferenceLineInfoById(frame->ego_lane_id());
  const bool faster_clear =
      !side_feasible && out.faster && !body_conflict &&
      !SeedMovesToward(X_ref, worst_idx, -out.side,
                       ego_lane ? &ego_lane->reference_line() : nullptr);
  const int pass_step = faster_clear ? PassAheadStep(kin) : -1;
  if (side_feasible) {
    out.action = Action::kPass;
    if (out.squeeze) {
      out.lat.push_speed = SideClosingSpeed(obs, kin, X_ref[0], out.side);
    }
  } else if (pass_step > 0) {
    // 比自车快、仅余量不足的车，不制动也会到前方：让其先行，到前方后按前车跟随。
    // 朝它靠近的候选照常让行，否则会在评估中反超被选中（L4-38702、L4-39846）。
    out.action = Action::kYield;
    out.reason = Reason::kFasterPass;
    out.lon.from_step = pass_step;
    ADEBUG << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id()
           << " is faster by " << out.dv << "m/s, gets ahead at step "
           << pass_step << ", let it pass";
  } else if (!body_conflict && (kin.dv < 0.0 || faster_clear) &&
             IsSlowOvertake(obs, kin, entry_step)) {
    // 正被超的慢车：对它的余量压到当前净距，横向守住当前位置，不往路沿靠，也不
    // 减速退到它后面（L4-43359）。
    // Same for a long faster car that needs longer than kFasterPassTime to pass
    // (L4-46936).
    out.action = Action::kPass;
    out.reason = Reason::kSlowOvertake;
    out.lat.hold = true;
    out.lat.pure = true;
    out.lat.stay = true;
    out.lat.no_edge_extra = true;
    ADEBUG << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id()
           << " overtakes side by side, dv=" << kin.dv
           << "m/s, lat_gap=" << kin.lat_gap << "m, need_l=" << out.need_l
           << " bounds=[" << out.side_min << ","
           << out.side_max << "] -- hold and overtake";
  } else {
    // 车身两侧都放不下且种子撞上车头前方目标：无法绕行，停到其后方。EUDM 未考虑
    // 的目标（如 polygon）种子会直接穿过（L4-42326）。
    const bool body_blocked = need_l_left - margin > out.side_max &&
                              need_l_right + margin < out.side_min;
    if (body_conflict && body_blocked && !out.squeeze && !out.faster &&
        kin.lon_gap[0] > 0.0) {
      out.action = Action::kStop;
    } else {
      out.action = !body_conflict && ObstacleWalls::IsStationary(obs) ? Action::kPass
                                                       : Action::kYield;
    }
    out.reason = Reason::kNoRoom;
    out.lon.early = out.action == Action::kYield;
    AWARN << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id()
          << " no room within avoid cap, need_l=" << need_l_left << "/"
          << need_l_right << " bounds=[" << out.side_min << ","
          << out.side_max << "] margin=" << margin
          << " body_conflict=" << body_conflict << " -- "
          << ObstacleTreatment::Name(out.action) << " on the "
          << (out.side > 0 ? "left" : "right") << " and drop behind";
  }
  return out;
}

bool ObstacleDecider::IsNewTrack(const ConstraintObstacle& obs) const {
  if (track_ages_ == nullptr || obs.obstacle_ptr == nullptr ||
      obs.obstacle_ptr->is_occ() || ObstacleWalls::IsStationary(obs)) {
    return false;
  }
  const auto it = track_ages_->find(obs.obstacle_ptr->id());
  return it != track_ages_->end() && it->second < kNewTrackFrames;
}

}  // namespace planning
}  // namespace deepway
