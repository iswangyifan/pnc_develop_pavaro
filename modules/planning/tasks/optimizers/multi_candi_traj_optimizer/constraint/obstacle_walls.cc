/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/obstacle_walls.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/constraint_params.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/math/math_utils.h"
#include "common/planning_gflags/planning_gflags.h"

#include <cmath>
#include <algorithm>
#include <limits>

namespace deepway {
namespace planning {
namespace {

// 可达性上限用的加速度。
constexpr double kLatAccelLimit = 2.0;  // m/s^2
// 无空间让行时从起点按此减速度后退
constexpr double kNoRoomRetreatDecel = 1.5;  // m/s^2
// 将切入的挤压车，车身净距低于此值才横向避让
constexpr double kClosingMinClear = 0.6;  // m
// 并排挤压车按当前横速外推的最长时间（L4-42350）
constexpr double kSqueezeCloseTime = 3.0;  // s
// A squeezing car keeps its lateral position this long: drift away in its
// prediction is ignored until then (L4-47868)
constexpr double kSqueezeHoldTime = 3.0;  // s
// 障碍物墙最多退到车身外这么远
const Clearance kHardClearance{kRearClearBuffer, kRearClearBuffer,
                               kRoadBoundsLimitBuffer};

// 车身与障碍物允许的重叠量，超过则拒绝候选
constexpr double kMaxBodyOverlap = 0.02;  // m

// 车速低于此值视为已停住，出口验收不查碰撞
constexpr double kStandstillSpeed = 0.1;  // m/s

// 参考点距碰撞多边形此范围内才建墙，预筛半径由其反推
constexpr double kConflictRange = 3.0;  // m

// 起点车速低于此值时，种子在目标正前/正后方的步不建横向墙。车速高时输出跟着种子
// 的节奏走，这些墙等于提前让，去掉会在贴边处多被拒（L4-38798）。
constexpr double kLonClearMaxSpeed = 15.0 / 3.6;  // m/s

// OCC 的安全余量：静止且轮廓来自感知多边形，无需跟车距离
constexpr double kLonSafetyMarginOcc = 1.0;  // m
constexpr double kLatSafetyMarginOcc = 0.3;  // m

// 逐步剪枝在 kConflictRange 反推的半径之外再留的余量。
constexpr double kStepPruneDriftMargin = 5.0;  // m

// 复用上一步碰撞多边形所允许的容差
constexpr double kPolyReuseHeadingTol = 5e-4;  // rad
constexpr double kPolyReusePoseEps = 1e-9;  // m^2
constexpr double kPolyReuseRearTol = 0.02;  // m

}  // namespace

void ObstacleWalls::Init(const MultiCandiTrajOptimizerConfig& config,
                         const double kappa_max) {
  truck_config_ = pnc::TruckConfigProvider::GetConfig();
  config_ = config;
  selector_.Init(config);
  horizon_ = config_.horizon();
  dt_ = config_.time_step();
  kappa_max_ = kappa_max;
}

bool ObstacleWalls::CollectObstacles(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::vector<State>& X_ref) {
  return selector_.Select(frame, reference_line_info, X_ref, kConflictRange,
                          &obstacles_);
}

void ObstacleWalls::AppendObstacleHalfPlanes(
    const ConstraintObstacle& obs, const std::vector<State>& X_ref,
    const RoadCorridor& road, std::vector<StepWalls>* const walls) const {
  const ObstacleTreatment& treat = obs.treatment;
  // 几何法向可偏离决策侧别的最大量，同时也是允许的纵向分量上限。
  constexpr double kSideEps = 0.2;
  // 侧面法向的纵向分量上限，与车道线让位同一斜度。
  const double kSideMaxLon =
      std::sqrt(1.0 - kLaneYieldNormalDot * kLaneYieldNormalDot);

  // 每步横向最大移动量，按种子弧长先打满再回正（¼κs²）封顶：纵向归 EUDM，墙
  // 不能迫使优化器加速换取横移。
  std::vector<double> lat_reach(horizon_ + 1, 0.0);
  // 纵向让行时每步最多比种子少走的距离：按 kLonDecelLimit 恒减速刹停，提前退的按
  // kNoRoomRetreatDecel。与求解器模型一致不加 jerk，否则近端要求偏小，解贴墙被拒。
  std::vector<double> retreat(horizon_ + 1, 0.0);
  const double v0 = std::max(0.0, X_ref[0](3));
  const double decel = treat.lon.early ? kNoRoomRetreatDecel : kLonDecelLimit;
  const double t_stop = v0 / decel;
  double seed_s = 0.0;
  for (int i = 1; i <= horizon_; ++i) {
    seed_s += (X_ref[i].head<2>() - X_ref[i - 1].head<2>()).norm();
    const double t = i * dt_;
    lat_reach[i] = std::min(0.5 * kLatAccelLimit * t * t,
                            0.25 * kappa_max_ * seed_s * seed_s);
    // 外推墙需在可达范围内，否则近端越墙停滞会使求解提前退出（L4-42350）
    if (treat.lat.push_speed > 0.0) {
      lat_reach[i] = std::min(lat_reach[i], kLatJerkLimit * t * t * t / 6.0);
    }
    const double tb = std::min(t, t_stop);
    const double brake_s = v0 * tb - 0.5 * decel * tb * tb;
    retreat[i] = std::max(0.0, seed_s - brake_s);
  }
  // 并排车当前的车身净距，上限为横向余量
  const double hold_clear =
      treat.lat.hold && obs.geo_polys[0].valid
          ? pnc::Clamp(SignedDistance(obs.geo_polys[0], X_ref[0].head<2>()),
                       0.0,
                       SpeedDependentLatMargin(config_.constraint_config(),
                                               X_ref[0](3), obs.vulnerable(),
                                               obs.large()))
          : 0.0;

  int guarded_steps = 0;
  int lon_clear_steps = 0;
  for (int i = 1; i <= horizon_; ++i) {
    const ConvexCollisionPoly& geo = obs.geo_polys[i];
    if (!geo.valid) {
      continue;
    }
    // 含余量的碰撞多边形
    const InflatedPoly full(obs, i);
    const Position p_ref = X_ref[i].head<2>();
    const double sd_ref = full.SignedDistance(p_ref);
    if (sd_ref > kConflictRange) {
      continue;
    }
    // 基向量取自车参考航向而非参考线切向；与路沿所用参考线系在变道、弯道中差一个
    // 航向角，AppendRoadHalfPlanes 跨系比较时需留容差。
    const Position t_ego(std::cos(X_ref[i](2)), std::sin(X_ref[i](2)));
    const Position n_ego(-t_ego(1), t_ego(0));
    if (treat.guard()) {
      guarded_steps += AppendGuardPlane(i, full, geo, p_ref, n_ego, walls) ? 1 : 0;
      continue;
    }

    // 沿法向外扩 r 等价于支撑值加 r，斜墙可达距离按横纵分量分配。
    const double lon_reach = 0.5 * kLonDecelLimit * i * dt_ * i * dt_;
    const auto append = [&](const Position& nrm, double support) {
      const double reach = std::abs(nrm.dot(n_ego)) * lat_reach[i] +
                           std::abs(nrm.dot(t_ego)) * lon_reach;
      (*walls)[i].fixed.push_back(ObstacleWall(
          nrm, support,
          SupportValue(geo, nrm) + kHardClearance.Along(nrm, t_ego, n_ego),
          nrm.dot(p_ref), reach));
    };

    // 种子横向落在碰撞多边形范围内，即其横向挡住种子
    const double side = n_ego.dot(p_ref);
    const bool lat_overlap =
        side <= full.Support(n_ego) && side >= -full.Support(-n_ego);

    // 纵向墙：刹得住则停在碰撞多边形近端之前，刹不住则不再前进。只在其横向挡住
    // 种子的步建（any_side 除外）。退不到其后方的步照加横向墙，hold 的退得到也加。
    bool behind = false;
    if (treat.lon_wall_at(i)) {
      if (treat.lon.any_side || lat_overlap) {
        const double rear = -full.Support(-t_ego) - treat.lon.extra_gap;
        const double seed = t_ego.dot(p_ref);
        behind = rear >= seed - retreat[i];
        // early：退不到的步也先退，避免跟踪不减速的种子把制动拖到远端
        const double wall = behind            ? rear
                            : treat.lon.early ? seed - retreat[i]
                                              : seed;
        append(-t_ego, -wall);
        if (behind && !treat.lat.hold) {
          continue;
        }
      }
      if (!treat.lateral_wall()) {
        continue;
      }
    }

    // 低速时种子在其正前/正后方且未进碰撞多边形的步，横向不冲突，不建横向墙。否则要求
    // 车还在其后方就整段横移到侧面外，够不着时会停车打方向再加速追。挤压车照旧守侧。
    if (v0 < kLonClearMaxSpeed && lat_overlap && sd_ref > 0.0 &&
        !treat.lat.hold) {
      ++lon_clear_steps;
      continue;
    }

    // 法向默认取碰撞多边形最近点指向种子的方向，pure 只用纯横向
    const Position n_side = treat.side > 0 ? n_ego : -n_ego;
    Position n = n_side;
    const Position sep = p_ref - NearestPointOnConvex(geo, p_ref);
    if (!treat.lat.pure && sep.norm() > 1e-6 &&
        SignedDistance(geo, p_ref) > 0.0) {
      const Position n_geo = sep.normalized();
      const double lon = n_geo.dot(t_ego);
      const Position t_obs(std::cos(obs.prediction[i](2)),
                           std::sin(obs.prediction[i](2)));
      if (n_geo.dot(n_side) >= -kSideEps && std::abs(lon) <= kSideEps) {
        n = n_geo;
      } else if (!obs.obstacle_ptr->is_occ() && n_geo.dot(n_side) > 0.0 &&
                 std::abs(n_geo.dot(t_obs)) <= kSideEps) {
        // 贴近其侧面时纯横向会计入远端车角，过斜则限制到上限
        const double lon_c =
            std::copysign(std::min(std::abs(lon), kSideMaxLon), lon);
        n = lon_c * t_ego + std::sqrt(1.0 - lon_c * lon_c) * n_side;
      }
    }

    const double support = full.Support(n);

    append(n, support);
    if (treat.lat.hold) {
      const double body = SupportValue(geo, n);
      HoldLimits lim;
      // 不比当前更近：可达量从种子算，种子靠近时近端墙会退让，这里按当前净距兜底
      lim.floor = std::min(support, body + hold_clear);
      // 并排挤压车：墙按其当前横速外推，上限为避让上限和路沿多留层
      if (treat.lat.push_speed > 0.0 && road.ok(i)) {
        const RoadCorridor::LateralBounds& b = road.bounds(i);
        const double cap_l = road.PushCap(i, treat.side);
        const double pushed =
            support +
            treat.lat.push_speed * std::min(i * dt_, kSqueezeCloseTime);
        lim.pushed = std::min({pushed, n.dot(p_ref) + lat_reach[i],
                               n.dot(b.proj_point + b.proj_normal * cap_l)});
      }
      // 至多保持自车当前横向位置，不被并道预测和补余量推向另一侧；并排的步净距不足
      // kClosingMinClear 时才让到该净距。
      if (treat.lat.stay && road.ok(i)) {
        const RoadCorridor::LateralBounds& b = road.bounds(i);
        const double stay = n.dot(b.proj_point + b.proj_normal * road.ego_l());
        lim.cap = behind ? stay : std::max(stay, body + kClosingMinClear);
      }
      ApplyHoldLimits(lim, &(*walls)[i].fixed.back());
      if (treat.lon_wall_at(i) || treat.lat.no_edge_extra) {
        (*walls)[i].no_edge_extra = true;
      }
    }
  }
  if (guarded_steps > 0) {
    ADEBUG << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id()
           << " side guard on " << guarded_steps << " steps";
  }
  if (lon_clear_steps > 0) {
    ADEBUG << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id()
           << " no lateral wall on " << lon_clear_steps
           << " steps ahead/behind";
  }
}

Wall ObstacleWalls::ObstacleWall(const Position& n, const double full,
                                        const double hard, const double seed,
                                        const double reach) {
  Wall wall;
  wall.n = n;
  // 沿法向最多只要求离开种子 reach
  wall.b = std::min(full, seed + reach);
  // 下界不得超过原值：某些方向车身 + 硬间距会大于含余量的位置
  wall.b_floor = std::min(wall.b, std::min(hard, seed + reach));
  wall.obstacle = true;
  return wall;
}

void ObstacleWalls::ApplyHoldLimits(const HoldLimits& lim,
                                           Wall* const wall) {
  wall->b = std::max(wall->b, lim.floor);
  wall->b = std::max(wall->b, lim.pushed);
  wall->b = std::min(wall->b, lim.cap);
  wall->b_floor = std::min(wall->b_floor, wall->b);
  wall->hold = true;
}

bool ObstacleWalls::AppendGuardPlane(const int step,
                                            const InflatedPoly& full,
                                            const ConvexCollisionPoly& geo,
                                            const Position& p_ref,
                                            const Position& n_ego,
                                            std::vector<StepWalls>* const walls)
    const {
  // 种子完全在其一侧且余量足够时才建；纵向错开的步不管
  for (const double side : {1.0, -1.0}) {
    const Position n = side * n_ego;
    const double b = full.Support(n);
    if (n.dot(p_ref) < b) {
      continue;
    }
    Wall wall;
    wall.n = n;
    wall.b = b;
    wall.b_floor = std::min(b, SupportValue(geo, n) + kRoadBoundsLimitBuffer);
    wall.obstacle = true;
    (*walls)[step].fixed.push_back(wall);
    return true;
  }
  return false;
}

void ObstacleWalls::BuildCollisionPolygons(
    const std::vector<State>& X_ref) {
  ego_geo_ = MakeEgoFootprints(truck_config_, X_ref);
  ego_axis_.resize(X_ref.size());
  for (size_t i = 0; i < X_ref.size(); ++i) {
    ego_axis_[i] << std::cos(X_ref[i](2)), std::sin(X_ref[i](2));
  }

  // 复用判据需比较后向伸出，预先计算
  std::vector<double> rear_reach(X_ref.size());
  for (size_t i = 0; i < X_ref.size(); ++i) {
    rear_reach[i] = RearReach(truck_config_, X_ref[i](3));
  }

  std::vector<PolyPoint> body;  // 逐步复用，避免每步一次堆分配
  for (auto& obs : obstacles_) {
    obs.geo_polys.resize(horizon_ + 1);
    obs.poly_axis.assign(horizon_ + 1, Position::Zero());
    for (int i = 0; i <= horizon_; ++i) {
      obs.geo_polys[i].Reset();
    }
    obs.clearance = ClearanceOf(obs, X_ref[0](3));
    if (obs.obstacle_ptr == nullptr || obs.body_local.size() < 3) {
      continue;
    }

    // 逐步剪枝半径，与 ObstacleSelector::IsRelevant 同源；超出半径的步建墙和穿透
    // 判定都用不到。
    const double prune_r = ClearanceReach(obs.clearance) + obs.circumradius +
                           M_SQRT2 * kConflictRange + kStepPruneDriftMargin;
    const double prune_r_sq = prune_r * prune_r;

    // 上一个真正建过的步，用于静止障碍物的复用。
    int cached = -1;
    const int last = std::min(horizon_, obs.last_step);
    for (int i = 0; i <= last; ++i) {
      if ((obs.prediction[i].head<2>() - X_ref[i].head<2>()).squaredNorm() >
          prune_r_sq) {
        continue;
      }
      // 障碍物未动且自车航向不变时多边形相同，直接复用
      if (cached >= 0 &&
          (obs.prediction[i].head<2>() - obs.prediction[cached].head<2>())
                  .squaredNorm() < kPolyReusePoseEps &&
          std::abs(pnc::NormalizeAngle(obs.prediction[i](2) -
                                       obs.prediction[cached](2))) <
              kPolyReuseHeadingTol &&
          std::abs(pnc::NormalizeAngle(X_ref[i](2) - X_ref[cached](2))) <
              kPolyReuseHeadingTol &&
          std::abs(rear_reach[i] - rear_reach[cached]) <
              kPolyReuseRearTol) {
        obs.geo_polys[i] = obs.geo_polys[cached];
        obs.poly_axis[i] = obs.poly_axis[cached];
        continue;
      }
      BuildPolyAt(&obs, i, &body);
      cached = i;
    }
  }
}

void ObstacleWalls::BuildPolyAt(ConstraintObstacle* const obs,
                                       const int i,
                                       std::vector<PolyPoint>* const body) {
  PlaceOutlineInto(obs->body_local, obs->prediction[i](0),
                   obs->prediction[i](1), obs->prediction[i](2), body);
  // body_local 已规范化，刚体变换只会挪动最低点。
  RotateToBottomStart(body);
  MinkowskiSumConvexInto(*body, ego_geo_[i], &obs->geo_polys[i]);
  obs->poly_axis[i] = ego_axis_[i];
}

void ObstacleWalls::UseRawPrediction(ConstraintObstacle* const obs) {
  if (static_cast<int>(ego_geo_.size()) != horizon_ + 1 ||
      obs->body_local.size() < 3) {
    return;
  }
  const double t0 = selector_.pred_t0();
  const double pred_end =
      obs->obstacle_ptr->GetPointAtTime(t0 + horizon_ * dt_).relative_time();
  for (int i = 0; i <= horizon_; ++i) {
    obs->prediction[i] = ObstacleSelector::RawPredictionAt(
        *obs->obstacle_ptr, t0 + i * dt_, dt_, pred_end,
        i > 0 ? &obs->prediction[i - 1] : nullptr);
  }
  obs->last_step = std::min(
      obs->last_step,
      ObstacleSelector::RawPredictionLastStep(*obs->obstacle_ptr, t0, dt_,
                                              horizon_));
  std::vector<PolyPoint> body;
  const int last = std::min(horizon_, obs->last_step);
  for (int i = 0; i <= horizon_; ++i) {
    obs->geo_polys[i].Reset();
    if (i <= last) {
      BuildPolyAt(obs, i, &body);
    }
  }
}

void ObstacleWalls::MarkSqueezing(Frame* const frame,
                                         const std::vector<State>& X_ref) {
  // 无车道线时不判挤压
  if (frame == nullptr || frame->ego_lane_id().empty()) {
    return;
  }
  const Position p0 = X_ref[0].head<2>();
  const Position t0(std::cos(X_ref[0](2)), std::sin(X_ref[0](2)));
  const double along = t0.dot(p0);
  const auto lane = frame->FindReferenceLineInfoById(frame->ego_lane_id());
  for (auto& obs : obstacles_) {
    // 锥桶、杆子等静止小目标不判挤压，按普通障碍物绕行
    if (obs.obstacle_ptr == nullptr ||
        obs.obstacle_ptr->is_occ() || IsStaticSmall(obs) ||
        obs.geo_polys.empty() || !obs.geo_polys[0].valid) {
      continue;
    }
    const double margin =
        SpeedDependentLatMargin(config_.constraint_config(), X_ref[0](3),
                                obs.vulnerable(), obs.large());
    // 自车参考点在 Minkowski 多边形纵向跨度内即两车身纵向重叠
    const ConvexCollisionPoly& geo = obs.geo_polys[0];
    if (along > SupportValue(geo, t0) || along < -SupportValue(geo, -t0)) {
      continue;
    }
    const double clear = SignedDistance(geo, p0);
    if (clear >= margin) {
      continue;
    }
    obs.treatment.squeeze = true;
    obs.last_step = horizon_;
    UseRawPrediction(&obs);
    const double held =
        lane ? HoldSqueezeLateral(lane->reference_line(), p0, &obs) : 0.0;
    ADEBUG << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id()
           << " squeezes ego, clear=" << clear
           << "m, use raw prediction, drift held=" << held << "m";
  }
}

double ObstacleWalls::HoldSqueezeLateral(const ReferenceLine& lane,
                                         const Position& ego,
                                         ConstraintObstacle* const obs) {
  pnc::SLPoint ego_sl;
  pnc::SLPoint sl0;
  const State& s0 = obs->prediction[0];
  if (!lane.XYToSL(pnc::Vec2d(ego(0), ego(1)), &ego_sl) ||
      !lane.XYToSL(pnc::Vec2d(s0(0), s0(1)), &sl0)) {
    return 0.0;
  }
  // +1: it is on the left of ego
  const double side = sl0.l() > ego_sl.l() ? 1.0 : -1.0;
  const int hold_steps = static_cast<int>(std::round(kSqueezeHoldTime / dt_));
  const int last = std::min(horizon_, obs->last_step);
  // Drift away from ego to drop; kept after the hold so the path stays smooth
  double shift = 0.0;
  double max_shift = 0.0;
  std::vector<PolyPoint> body;
  for (int i = 1; i <= last; ++i) {
    State& st = obs->prediction[i];
    pnc::SLPoint sl;
    if (!lane.XYToSL(pnc::Vec2d(st(0), st(1)), &sl)) {
      continue;
    }
    const bool hold = i <= hold_steps;
    if (hold) {
      shift = std::max(0.0, side * (sl.l() - sl0.l()));
    }
    pnc::Vec2d xy;
    sl.set_l(sl.l() - side * shift);
    if (shift <= 0.0 || !lane.SLToXY(sl, &xy)) {
      continue;
    }
    st(0) = xy.x();
    st(1) = xy.y();
    if (hold) {
      st(2) = lane.GetReferencePoint(sl.s()).theta();
    }
    BuildPolyAt(obs, i, &body);
    max_shift = std::max(max_shift, shift);
  }
  return max_shift;
}

bool ObstacleWalls::IsStaticSmall(const ConstraintObstacle& obs) {
  if (obs.obstacle_ptr == nullptr || !IsStationary(obs)) {
    return false;
  }
  // 锥桶、水马等路障，指示牌、杆子及静态小物体；车、人、动物不算
  using PO = pnc::PerceptionObstacle;
  const PO& po = obs.obstacle_ptr->perception_obstacle();
  switch (po.type()) {
    case PO::BARRIER:
      return po.sub_type() != PO::ST_BARRIER;  // 连续护栏不算
    case PO::SIGN:
    case PO::POLE:
    case PO::GENERAL_STATIC_OBSTACLE:
    case PO::UNKNOWN_UNMOVABLE:
      return true;
    default:
      return false;
  }
}

Clearance ObstacleWalls::ClearanceOf(const ConstraintObstacle& obs,
                                            const double v0,
                                            const bool with_small) const {
  const auto& cc = config_.constraint_config();
  Clearance clr;
  clr.front = SpeedDependentLonMargin(cc, v0);
  clr.rear = kRearClearBuffer;
  clr.lat = SpeedDependentLatMargin(cc, v0);
  if (obs.obstacle_ptr != nullptr && obs.obstacle_ptr->is_occ()) {
    // OCC 静止且轮廓来自感知多边形，不需要跟车距离
    clr.front = kLonSafetyMarginOcc;
    clr.lat = kLatSafetyMarginOcc;
  } else if (with_small && IsStaticSmall(obs)) {
    clr.lat = std::max(0.0, clr.lat - kSmallLatMarginCut);
  } else if (obs.vulnerable()) {
    clr.lat = SpeedDependentLatMargin(cc, v0, true);
  } else if (obs.large()) {
    clr.lat = SpeedDependentLatMargin(cc, v0, false, true);
  }
  return clr;
}

bool ObstacleWalls::IsStationary(const ConstraintObstacle& obs) {
  if (obs.prediction.empty()) {
    return false;
  }
  for (const State& p : obs.prediction) {
    if (std::abs(p(3)) >= kStationarySpeed) {
      return false;
    }
  }
  return true;
}

double ObstacleWalls::MaxPenetration(const std::vector<State>& X) {
  double max_depth = 0.0;
  if (static_cast<int>(X.size()) != horizon_ + 1) {
    return max_depth;
  }
  std::vector<PolyPoint> body;
  for (auto& obs : obstacles_) {
    if (static_cast<int>(obs.geo_polys.size()) != horizon_ + 1) {
      continue;
    }
    // 碰撞多边形在以障碍物原点为心、两者外接半径之和为半径的圆内，圆外无穿透；
    // 补建判据比剪枝半径紧（不含 √2 和漂移余量）。
    const double reach = ClearanceReach(obs.clearance) + obs.circumradius;
    const double reach_sq = reach * reach;
    // 从 i=1 起，i=0 为固定初始状态
    const int last = std::min(horizon_, obs.last_step);
    for (int i = 1; i <= last; ++i) {
      if (!obs.geo_polys[i].valid) {
        // 该步已被剪枝：剪枝按 X_ref，这里查的是 X_，偏差较大时仍可能触及，需补建
        if (static_cast<int>(ego_geo_.size()) != horizon_ + 1 ||
            obs.body_local.size() < 3 ||
            (obs.prediction[i].head<2>() - X[i].head<2>()).squaredNorm() >
                reach_sq) {
          continue;
        }
        BuildPolyAt(&obs, i, &body);
        if (!obs.geo_polys[i].valid) {
          continue;
        }
      }
      const double d = InflatedPoly(obs, i).SignedDistance(X[i].head<2>());
      if (d < 0.0) {
        max_depth = std::max(max_depth, -d);
      }
    }
  }
  return max_depth;
}

ObstacleWalls::PenetrationCheck
ObstacleWalls::CheckOutputPenetration(
    const std::vector<State>& X,
    const std::vector<std::string>& stop_ids) const {
  PenetrationCheck out;
  const double invalid = std::numeric_limits<double>::infinity();
  out.full = out.body = out.stop_full = invalid;
  out.rejected = true;
  if (static_cast<int>(X.size()) != horizon_ + 1) {
    return out;
  }
  for (const auto& state : X) {
    if (!state.allFinite()) {
      return out;
    }
  }
  // 自车轮廓按输出航向重建
  const std::vector<std::vector<PolyPoint>> ego_geo =
      MakeEgoFootprints(truck_config_, X);

  double full_max = 0.0;
  double body_max = 0.0;
  double stop_max = 0.0;
  std::vector<PolyPoint> body;
  ConvexCollisionPoly poly;
  for (const auto& obs : obstacles_) {
    // 退化轮廓与 BuildCollisionPolygons 一样跳过，不因单个异常障碍物拒绝候选
    if (obs.body_local.size() < 3 ||
        static_cast<int>(obs.prediction.size()) != horizon_ + 1) {
      continue;
    }
    // 按当前预测重新取余量：让行换原始预测后，静止小目标的判定可能变
    const Clearance clr = ClearanceOf(obs, X[0](3), false);
    const bool is_stop =
        obs.obstacle_ptr != nullptr &&
        std::find(stop_ids.begin(), stop_ids.end(),
                  obs.obstacle_ptr->id()) != stop_ids.end();
    // 外接圆外无穿透，与 MaxPenetration 的补建判据同源
    const double reach = ClearanceReach(clr) + obs.circumradius;
    const double reach_sq = reach * reach;
    const int last = std::min(horizon_, obs.last_step);
    double obs_full = 0.0;
    double obs_body = 0.0;
    int obs_step = -1;
    for (int i = 1; i <= last; ++i) {
      if (!obs.prediction[i].allFinite() || X[i](3) < kStandstillSpeed) {
        continue;
      }
      if ((obs.prediction[i].head<2>() - X[i].head<2>()).squaredNorm() >
          reach_sq) {
        continue;
      }
      PlaceOutlineInto(obs.body_local, obs.prediction[i](0),
                       obs.prediction[i](1), obs.prediction[i](2), &body);
      RotateToBottomStart(&body);
      MinkowskiSumConvexInto(body, ego_geo[i], &poly);
      if (!poly.valid) {
        continue;
      }
      const Position axis(std::cos(X[i](2)), std::sin(X[i](2)));
      const double d_full =
          InflatedPoly(poly, clr, axis).SignedDistance(X[i].head<2>());
      // 含余量的多边形未穿透时车身也不会
      if (d_full >= 0.0) {
        continue;
      }
      full_max = std::max(full_max, -d_full);
      if (is_stop) {
        stop_max = std::max(stop_max, -d_full);
      }
      // 不让行的后方超车和远端冲突，种子已重叠的步不计
      if (obs.treatment.seed_overlap_step > 0 &&
          i >= obs.treatment.seed_overlap_step) {
        continue;
      }
      const double d_body = SignedDistance(poly, X[i].head<2>());
      if (d_body < 0.0) {
        body_max = std::max(body_max, -d_body);
      }
      if (-d_full > obs_full) {
        obs_full = -d_full;
        obs_body = std::max(0.0, -d_body);
        obs_step = i;
      }
    }
    if (FLAGS_enable_mcto_debug_print && obs_step > 0) {
      AINFO << "[MCTO_DBG] pen obs="
            << (obs.obstacle_ptr != nullptr ? obs.obstacle_ptr->id() : std::string("?"))
            << " step=" << obs_step << " full=" << obs_full << " body=" << obs_body
            << " x=" << X[obs_step](0) << " y=" << X[obs_step](1);
    }
  }
  out.full = full_max;
  out.body = body_max;
  out.stop_full = stop_max;
  out.rejected = body_max > kMaxBodyOverlap;
  return out;
}

std::vector<ObstacleWalls::ObstacleBoundInfo>
ObstacleWalls::GetObstacleBounds() const {
  std::vector<ObstacleBoundInfo> result;
  result.reserve(obstacles_.size());
  for (const auto& obs : obstacles_) {
    if (obs.obstacle_ptr == nullptr) continue;
    ObstacleBoundInfo info;
    info.obstacle_id = obs.obstacle_ptr->id();
    info.action = obs.treatment.action;
    info.reason = obs.treatment.reason;
    info.first_step = obs.treatment.first_step >= 0
                          ? obs.treatment.first_step
                          : obs.treatment.lon.from_step;
    // 画含余量的碰撞多边形
    info.polygons_per_step.reserve(obs.geo_polys.size());
    for (size_t i = 0; i < obs.geo_polys.size(); ++i) {
      if (obs.geo_polys[i].valid && i < obs.poly_axis.size()) {
        info.polygons_per_step.push_back(
            InflatedVertices(InflatedPoly(obs, static_cast<int>(i))));
      } else {
        info.polygons_per_step.push_back({});
      }
    }
    result.push_back(info);
  }
  return result;
}

std::vector<PolyPoint> ObstacleWalls::InflatedVertices(
    const InflatedPoly& poly) {
  std::vector<PolyPoint> out;
  const ConvexCollisionPoly& geo = poly.geo;
  const size_t n = geo.normals.size();
  if (!geo.valid || n < 3) {
    return out;
  }
  // 每条边外移后，相邻两边的交点即新顶点；外扩只会让边变长，不会消失
  out.reserve(n);
  for (size_t j = 0; j < n; ++j) {
    const Position& a = geo.normals[(j + n - 1) % n];
    const Position& b = geo.normals[j];
    const double det = a(0) * b(1) - a(1) * b(0);
    if (std::abs(det) < 1e-9) {
      continue;
    }
    const double oa = geo.offsets[(j + n - 1) % n] +
                      poly.clr.Along(a, poly.t_ego, poly.n_ego);
    const double ob = geo.offsets[j] + poly.clr.Along(b, poly.t_ego, poly.n_ego);
    out.emplace_back((oa * b(1) - ob * a(1)) / det,
                     (a(0) * ob - b(0) * oa) / det);
  }
  return out;
}

}  // namespace planning
}  // namespace deepway
