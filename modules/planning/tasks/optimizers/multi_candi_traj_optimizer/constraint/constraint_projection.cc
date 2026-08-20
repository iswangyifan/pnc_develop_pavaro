/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/constraint_projection.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/math/math_utils.h"

#include <cmath>
#include <algorithm>
#include <limits>

namespace deepway {
namespace planning {
namespace {

// 可达性上限用的加速度。
constexpr double kLatAccelLimit = 2.0;  // m/s^2
constexpr double kLonDecelLimit = 2.0;  // m/s^2

// 车身到边界的最小硬间距，"过不过得去"的物理判据，不随速度变化。
constexpr double kRoadBoundsLimitBuffer = 0.2;  // m

// 判"参考轨迹和这个障碍物到底冲不冲突"的死区
constexpr double kConflictDeadBand = 0.05;  // m

// 参考点离碰撞多边形多远之内才建墙。预筛半径由它反推，两者必须同源。
constexpr double kConflictRange = 3.0;  // m

// OCC 的安全余量。它静止且轮廓来自感知多边形，不需要跟车距离。
constexpr double kLonSafetyMarginOcc = 1.0;  // m
constexpr double kLatSafetyMarginOcc = 0.2;  // m

// 车道线给障碍物让位所需的法向贴合度。再斜的墙语义是"跟在后面"，该减速。
constexpr double kLaneYieldNormalDot = 0.9;

// 自车压线起步时，把参考点收回车道内所需的时间。
constexpr double kLaneReturnTime = 3.0;  // s

// 选路沿基准车道线的门槛：允许超出车道边线的量，以及往前必须还剩的长度。
constexpr double kLaneRefLateralMargin = 0.5;    // m
constexpr double kLaneRefMinRemainLength = 30.0; // m

}  // namespace

void ConstraintProjection::Init(
    const std::shared_ptr<PlanningInternal>& internal,
    const MultiCandiTrajOptimizerConfig& config) {
  truck_config_ = pnc::TruckConfigProvider::GetConfig();
  config_ = config;
  selector_.Init(internal, config);
  horizon_ = config_.horizon();
  dt_ = config_.time_step();
  
  double acc_min = FLAGS_longitudinal_acceleration_lower_bound - 0.5;
  double acc_max = pnc::TruckStateProvider::GetMaxAcceleration() + 0.5;
  ADEBUG << "ConstraintProjection Init: acc_min=" << acc_min
         << ", acc_max=" << acc_max;
  double steer_ratio = truck_config_.tractor_config().steer_ratio();
  double steer_limit = 950.0 / 180.0 * M_PI / steer_ratio;
  ADEBUG << "ConstraintProjection Init: steer_limit=" << steer_limit << " rad ("
         << steer_limit * steer_ratio * 180.0 / M_PI
         << " deg at wheel), equivalent kappa: "
         << std::tan(steer_limit) /
                truck_config_.tractor_config().wheel_base();

  u_min_ << acc_min, -steer_limit;
  u_max_ << acc_max, steer_limit;
}

void ConstraintProjection::ClampControls(std::vector<Control>* const U) const {
  if (U == nullptr) {
    return;
  }
  for (auto& u : *U) {
    u = u.cwiseMax(u_min_).cwiseMin(u_max_);
  }
}

bool ConstraintProjection::ProjectControl(const std::vector<Control>& U_traj,
                                          AdmmData* const admm_data) {
  if (admm_data == nullptr || admm_data->sigma <= 0) {
    return false;
  }
  if (U_traj.size() != horizon_ || admm_data->lambda_u.size() != horizon_) {
    return false;
  }
  admm_data->z_u.resize(horizon_);
  double sigma = admm_data->sigma;

  for (int i = 0; i < horizon_; ++i) {
    Control u_target = U_traj[i] + admm_data->lambda_u[i] / sigma;
    Control z_u = u_target.cwiseMax(u_min_).cwiseMin(u_max_);
    admm_data->z_u[i] = z_u;
  }

  return true;
}

bool ConstraintProjection::ProjectState(const std::vector<State>& X_traj,
                                        const std::vector<State>& X_ref,
                                        AdmmData* const admm_data) {
  if (X_traj.size() != horizon_ + 1 || X_ref.size() != horizon_ + 1) {
    return false;
  }
  if (admm_data == nullptr || admm_data->sigma <= 0 ||
      admm_data->lambda_x.size() != horizon_ + 1) {
    return false;
  }

  admm_data->z_x.resize(horizon_ + 1);
  // X[0] 是固定初始状态，z_x[0] 必须等于它，否则 lambda_x[0] 会累积发散。
  admm_data->z_x[0] = X_traj[0];
  for (int i = 1; i <= horizon_; ++i) {
    admm_data->z_x[i] = X_traj[i] + admm_data->lambda_x[i] / admm_data->sigma;
  }

  // xy：障碍物与路沿的半平面一起解交集。
  ProjectXyHalfPlanes(admm_data);
  ProjectThetaAndVelocity(X_ref, admm_data);

  return true;
}

void ConstraintProjection::ProjectXyHalfPlanes(AdmmData* const admm_data) {
  infeasible_steps_ = 0;
  worst_infeasibility_ = 0.0;
  if (static_cast<int>(step_half_planes_.size()) != horizon_ + 1) {
    return;
  }
  // 半平面数量典型 2~4 条（路沿两条 + 障碍物），角度分散，几轮循环投影就够。
  constexpr int kMaxSweeps = 8;
  constexpr double kFeasTol = 1e-3;
  for (int i = 1; i <= horizon_; ++i) {
    if (step_half_planes_[i].empty()) {
      continue;
    }
    Position p = admm_data->z_x[i].head<2>();
    const double residual =
        ProjectOntoHalfPlanes(step_half_planes_[i], kMaxSweeps, &p);
    admm_data->z_x[i](0) = p(0);
    admm_data->z_x[i](1) = p(1);
    if (residual > kFeasTol) {
      ++infeasible_steps_;
      worst_infeasibility_ = std::max(worst_infeasibility_, residual);
    }
  }
}

std::shared_ptr<ReferenceLineInfo>
ConstraintProjection::FindLaneCenterReferenceLine(
    Frame* const frame, const pnc::Vec2d& xy_point) const {
  auto cur_info = frame->GetCurrentReferenceLineInfo();
  std::shared_ptr<ReferenceLineInfo> nearest = nullptr;
  double min_abs_l = std::numeric_limits<double>::infinity();
  for (const auto& info : frame->GetReferenceLineInfos()) {
    if (info == nullptr ||
        info->reference_line().platoon_property().type !=
            PlatooningRefLineProperty::Type::LANE_CENTER_LINE) {
      continue;
    }
    const auto& line = info->reference_line();
    pnc::SLPoint sl;
    double lane_left = 0.0;
    double lane_right = 0.0;
    if (!line.XYToSL(xy_point, &sl) ||
        !line.GetLaneWidth(sl.s(), &lane_left, &lane_right)) {
      continue;
    }
    if (sl.l() > lane_left + kLaneRefLateralMargin ||
        sl.l() < -lane_right - kLaneRefLateralMargin) {
      continue;
    }
    if (line.length() - sl.s() < kLaneRefMinRemainLength) {
      continue;
    }
    if (info == cur_info) {
      return info;
    }
    if (std::fabs(sl.l()) < min_abs_l) {
      min_abs_l = std::fabs(sl.l());
      nearest = info;
    }
  }
  return nearest;
}

bool ConstraintProjection::ComputeLateralBounds(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const pnc::Vec2d& xy_point, const int step,
    LateralBounds* const bounds) const {
  if (frame == nullptr || reference_line_info == nullptr || bounds == nullptr) {
    return false;
  }
  const auto& reference_line = reference_line_info->reference_line();
  // 所有横向量都以查询点在本参考线上的投影点为原点。
  const pnc::PathPoint proj =
      reference_line.GetReferencePoint(xy_point.x(), xy_point.y());
  const pnc::Vec2d proj_xy(proj.x(), proj.y());
  const auto lane_info = FindLaneCenterReferenceLine(frame, proj_xy);

  pnc::SLPoint proj_sl;
  const bool has_lane =
      lane_info != nullptr &&
      lane_info->reference_line().XYToSL(proj_xy, &proj_sl);

  // 本参考线就是车道中心线时直接读它的路宽，否则换算到最近的车道中心线上读。
  double left_width = 0.0;
  double right_width = 0.0;
  bool from_lane_line = false;
  if (has_lane && reference_line.platoon_property().type !=
                      PlatooningRefLineProperty::Type::LANE_CENTER_LINE) {
    from_lane_line = lane_info->reference_line().GetRoadWidth(
        proj_sl.s(), &left_width, &right_width);
    if (from_lane_line) {
      left_width -= proj_sl.l();
      right_width += proj_sl.l();
    }
  }
  if (!from_lane_line) {
    pnc::SLPoint sl;
    if (!reference_line.XYToSL(xy_point, &sl) ||
        !reference_line.GetRoadWidth(sl.s(), &left_width, &right_width)) {
      return false;
    }
  }

  const double inset =
      0.5 * truck_config_.tractor_config().width() + kRoadBoundsLimitBuffer;
  bounds->road_max = left_width - inset;
  bounds->road_min = -right_width + inset;
  bounds->motion_max = bounds->road_max;
  bounds->motion_min = bounds->road_min;

  // 决策层没让变道：参考点收进车道线，车身仍可压线避让，整车挪过去才算变道。
  if (!has_eudm_decision_ || eudm_allow_cross_lane_ || !has_lane) {
    return true;
  }
  double lane_left = 0.0;
  double lane_right = 0.0;
  if (!lane_info->reference_line().GetLaneWidth(proj_sl.s(), &lane_left,
                                                &lane_right)) {
    return true;
  }
  // 自车已压出车道线时起点要容得下它，再按 kLaneReturnTime 线性收回车道内。
  const double lane_max = lane_left - proj_sl.l();
  const double lane_min = -lane_right - proj_sl.l();
  const double keep = 1.0 - pnc::Clamp(step * dt_ / kLaneReturnTime, 0.0, 1.0);
  bounds->motion_max = std::min(
      bounds->road_max, lane_max + keep * std::max(0.0, ego_l_ - lane_max));
  bounds->motion_min = std::max(
      bounds->road_min, lane_min - keep * std::max(0.0, lane_min - ego_l_));
  return true;
}

void ConstraintProjection::ProjectThetaAndVelocity(
    const std::vector<State>& X_ref,
    AdmmData* const admm_data) {
  if (admm_data == nullptr || X_ref.size() != horizon_ + 1) {
    return;
  }

  double v_min = 0.0;
  double v_max = 30.0;

  constexpr double kMaxThetaDeviation = M_PI / 10.0;
  // 逐步航向变化上限取自行车模型极限 dθ = v·dt·tan(δ_max)/L，与转向限幅同源。
  const double kappa_max =
      std::tan(u_max_(1)) / truck_config_.tractor_config().wheel_base();

  for (int i = 0; i <= horizon_; ++i) {
    double v_target = admm_data->z_x[i](3);
    admm_data->z_x[i](3) = pnc::Clamp(v_target, v_min, v_max);

    double theta_target = admm_data->z_x[i](2);
    double theta_ref = X_ref[i](2);
    
    // 相对参考航向的偏离限幅
    double theta_diff = pnc::AngleDiff(theta_ref, theta_target);
    if (std::abs(theta_diff) > kMaxThetaDeviation) {
      double sign = (theta_diff > 0) ? 1.0 : -1.0;
      theta_target = pnc::NormalizeAngle(theta_ref + sign * kMaxThetaDeviation);
    }

    // 相邻两点的航向变化限幅：取运动学极限与参考自身变化率 1.2 倍中的大者。
    if (i > 0) {
      // 该区间的航向变化由段起点速度驱动，与自行车模型一步推进口径一致。
      const double kin_delta =
          std::max(0.0, X_ref[i - 1](3)) * config_.time_step() * kappa_max;
      double ref_delta =
          std::abs(pnc::AngleDiff(X_ref[i - 1](2), X_ref[i](2)));
      double theta_delta_limit = std::max(kin_delta, ref_delta * 1.2);
      double theta_prev = admm_data->z_x[i - 1](2);
      double delta_theta = pnc::AngleDiff(theta_prev, theta_target);
      if (std::abs(delta_theta) > theta_delta_limit) {
        double sign = (delta_theta > 0) ? 1.0 : -1.0;
        theta_target = pnc::NormalizeAngle(theta_prev + sign * theta_delta_limit);
      }
    }

    admm_data->z_x[i](2) = pnc::NormalizeAngle(theta_target);
  }
}

bool ConstraintProjection::CollectObstacles(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::vector<State>& X_ref) {
  return selector_.Select(frame, reference_line_info, X_ref, kConflictRange,
                          &obstacles_);
}

ConstraintProjection::PassDecision
ConstraintProjection::DetermineObstaclePassDirection(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const ConstraintObstacle& obs, const std::vector<State>& X_ref,
    const Eigen::MatrixXd& tx_ref, const Eigen::MatrixXd& ty_ref) const {
  // 只量车身多边形的实际重叠
  int worst_idx = -1;
  double worst_penetration = kConflictDeadBand;
  for (int i = 0; i <= horizon_; ++i) {
    const double penetration =
        -SignedDistance(obs.geo_polys[i], X_ref[i].head<2>());
    if (penetration > worst_penetration) {
      worst_penetration = penetration;
      worst_idx = i;
    }
  }
  // 车身撞不上，再看横向余量够不够：够就完全不管，不够只做贴让。
  const bool body_conflict = worst_idx >= 0;
  if (!body_conflict) {
    double crowding = kConflictDeadBand;
    for (int i = 0; i <= horizon_; ++i) {
      const double d =
          -SignedDistance(obs.collision_polys[i], X_ref[i].head<2>());
      if (d > crowding) {
        crowding = d;
        worst_idx = i;
      }
    }
    if (worst_idx < 0) {
      return PassDecision::kNoConflict;
    }
  }

  const Position ref_pt = X_ref[worst_idx].head<2>();
  const State& obs_state = obs.prediction[worst_idx];
  const Position obs_center = obs_state.head<2>();
  const Position ref_to_obs = obs_center - ref_pt;
  const double cross_val = tx_ref(0, worst_idx) * ref_to_obs(1) -
                           ty_ref(0, worst_idx) * ref_to_obs(0);
  double direction = cross_val > 0 ? -1.0 : 1.0;

  // 只是余量不够：照参考所在那侧让一点，不做可行性否决，也不退纵向跟停。
  if (!body_conflict) {
    return direction > 0.0 ? PassDecision::kEvadeLeft
                           : PassDecision::kEvadeRight;
  }

  // 横向范围要取冲突时刻的：切入目标此刻还在隔壁车道。
  const pnc::Vec2d obs_point(obs_center(0), obs_center(1));
  const pnc::Box2d obs_box(obs_point, obs_state(2), 2.0 * obs.half_length, 2.0 * obs.half_width);
  SLBoundary sl_boundary;
  if (!reference_line_info->reference_line().GetSLBoundary(obs_box,
                                                           &sl_boundary)) {
    return PassDecision::kBlocked;
  }

  // 必须与路沿半平面共用同一套边界，否则会定出一个自己都实现不了的方向。
  LateralBounds bounds;
  if (!ComputeLateralBounds(frame, reference_line_info, obs_point, worst_idx,
                            &bounds)) {
    return PassDecision::kBlocked;
  }

  // 只问"车身过不过得去"：物理半宽 + 硬间距
  const double pass_half_width =
      0.5 * truck_config_.tractor_config().width() + kRoadBoundsLimitBuffer;

  // 从障碍物某一侧过去，自车参考点需要到达的横向位置。
  const double need_l_left = sl_boundary.end_l() + pass_half_width;
  const double need_l_right = sl_boundary.start_l() - pass_half_width;
  const bool left_feasible = need_l_left <= bounds.motion_max;
  const bool right_feasible = need_l_right >= bounds.motion_min;

  if (direction > 0.0 && !left_feasible) {
    direction = right_feasible ? -1.0 : 0.0;
  } else if (direction < 0.0 && !right_feasible) {
    direction = left_feasible ? 1.0 : 0.0;
  }

  // 两侧都绕不过去时记 kBlocked：横向无解，交给纵向"跟在后面"的半平面处理
  if (direction == 0.0) {
    AWARN << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id()
          << " boxed in: no feasible evade side, need_l=" << need_l_left << "/"
          << need_l_right << " bounds=[" << bounds.motion_min << ","
          << bounds.motion_max
          << "] keep_lane=" << (has_eudm_decision_ && !eudm_allow_cross_lane_)
          << " -- falling back to longitudinal (keep behind)";
  }

  ADEBUG << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id()
         << " conflicts with reference at step " << worst_idx
         << " (penetration=" << worst_penetration
         << "m), direction=" << direction;
  return direction > 0.0   ? PassDecision::kEvadeLeft
         : direction < 0.0 ? PassDecision::kEvadeRight
                           : PassDecision::kBlocked;
}

// 约束硬度排序，冲突时软的先让：路沿 > 车身硬间距 > 障碍物舒适余量 > 保持车道。
// 后两级分别由 AppendRoadHalfPlanes 和 RelaxInfeasibleSteps 让位，路沿永不退。
void ConstraintProjection::BuildStepConstraints(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::vector<State>& X_ref) {
  step_half_planes_.assign(horizon_ + 1, {});
  step_relaxed_b_.assign(horizon_ + 1, {});
  infeasible_steps_ = 0;
  worst_infeasibility_ = 0.0;
  if (static_cast<int>(X_ref.size()) != horizon_ + 1) {
    AERROR << "BuildStepConstraints: X_ref size mismatch, expected "
           << horizon_ + 1 << " got " << X_ref.size();
    return;
  }

  BuildCollisionPolygons(X_ref);

  ego_l_ = 0.0;
  if (reference_line_info != nullptr) {
    pnc::SLPoint sl;
    if (reference_line_info->reference_line().XYToSL(
            pnc::Vec2d(X_ref[0](0), X_ref[0](1)), &sl)) {
      ego_l_ = sl.l();
    }
  }

  Eigen::MatrixXd tx_ref(1, horizon_ + 1), ty_ref(1, horizon_ + 1);
  for (int i = 0; i <= horizon_; ++i) {
    tx_ref(0, i) = std::cos(X_ref[i](2));
    ty_ref(0, i) = std::sin(X_ref[i](2));
  }

  for (const auto& obs : obstacles_) {
    if (obs.obstacle_ptr == nullptr ||
        static_cast<int>(obs.collision_polys.size()) != horizon_ + 1 ||
        static_cast<int>(obs.geo_polys.size()) != horizon_ + 1) {
      continue;
    }
    const PassDecision decision = DetermineObstaclePassDirection(
        frame, reference_line_info, obs, X_ref, tx_ref, ty_ref);
    if (decision == PassDecision::kNoConflict) {
      continue;
    }
    const double direction = decision == PassDecision::kEvadeLeft    ?  1.0
                             : decision == PassDecision::kEvadeRight ? -1.0
                                                                     :  0.0;
    AppendObstacleHalfPlanes(obs, X_ref, direction);
  }

  AppendRoadHalfPlanes(frame, reference_line_info, X_ref);
  RelaxInfeasibleSteps(X_ref);
}

void ConstraintProjection::AppendObstacleHalfPlanes(
    const ConstraintObstacle& obs, const std::vector<State>& X_ref,
    double direction) {
  // 几何法向可偏离决策侧别的最大量，同时也是允许的纵向分量上限。
  constexpr double kSideEps = 0.2;

  for (int i = 1; i <= horizon_; ++i) {
    const ConvexCollisionPoly& full = obs.collision_polys[i];
    if (!full.valid) {
      continue;
    }
    const Position p_ref = X_ref[i].head<2>();
    if (SignedDistance(full, p_ref) > kConflictRange) {
      continue;
    }
    // 这组基取自车参考航向，不是参考线切向。绕行侧别本来就该按自车运动方向
    // 定，但它和路沿用的参考线系在变道、弯道上会差一个航向角，
    // AppendRoadHalfPlanes 里跨两系比较时要留容差。
    const Position t_ego(std::cos(X_ref[i](2)), std::sin(X_ref[i](2)));
    const Position n_ego(-t_ego(1), t_ego(0));
    const ConvexCollisionPoly& geo =
        obs.geo_polys[i].valid ? obs.geo_polys[i] : full;

    // 半平面与退让下界成对写入，下标要对得上。沿法向外扩 r 等价于支撑值加 r。
    const auto append = [&](const Position& nrm, double accel) {
      const double hard = std::abs(nrm.dot(n_ego)) * kRoadBoundsLimitBuffer +
                          std::abs(nrm.dot(t_ego)) * kRearClearBuffer;
      const HalfPlane h =
          ReachableHalfPlane(nrm, SupportValue(full, nrm), p_ref, i, accel);
      step_half_planes_[i].push_back(h);
      // 下界不得超过原值：某些方向 geo + 硬间距会大于完整多边形。
      step_relaxed_b_[i].push_back(std::min(
          h.b, ReachableHalfPlane(nrm, SupportValue(geo, nrm) + hard, p_ref, i,
                                  accel)
                   .b));
    };

    // 两侧都绕不过去：退化成"跟在后面"。障碍物必须在前方，否则会要求倒退。
    if (direction == 0.0) {
      if (t_ego.dot(obs.prediction[i].head<2>() - p_ref) > 0.0) {
        append(-t_ego, kLonDecelLimit);
      }
      continue;
    }

    // 法向取"从碰撞多边形最近点指向种子"，读出贴合障碍物几何的墙。
    const Position n_side = direction > 0.0 ? n_ego : -n_ego;
    Position n = n_side;
    const Position sep = p_ref - NearestPointOnConvex(geo, p_ref);
    if (sep.norm() > 1e-6 && SignedDistance(geo, p_ref) > 0.0) {
      const Position n_geo = sep.normalized();
      if (n_geo.dot(n_side) >= -kSideEps &&
          std::abs(n_geo.dot(t_ego)) <= kSideEps) {
        n = n_geo;
      }
    }

    // 法向不再只有四个轴向，加速度预算按分量摊：对角墙同时要求横移和调速。
    append(n, std::abs(n.dot(n_ego)) * kLatAccelLimit +
                  std::abs(n.dot(t_ego)) * kLonDecelLimit);
  }
}

void ConstraintProjection::RelaxInfeasibleSteps(
    const std::vector<State>& X_ref) {
  constexpr int kSweeps = 6;
  constexpr double kFeasTol = 1e-3;
  constexpr int kLevels = 4;
  std::vector<double> b_full;
  for (int i = 1; i <= horizon_; ++i) {
    std::vector<HalfPlane>& hs = step_half_planes_[i];
    const std::vector<double>& floor_b = step_relaxed_b_[i];
    if (hs.size() < 2 || floor_b.size() != hs.size()) {
      continue;
    }
    Position p = X_ref[i].head<2>();
    if (ProjectOntoHalfPlanes(hs, kSweeps, &p) <= kFeasTol) {
      continue;
    }
    b_full.clear();
    for (const auto& h : hs) {
      b_full.push_back(h.b);
    }
    // 逐级退让，够用即止：一步到底会让任何一步不可行都变成全程贴车身走。
    for (int k = 1; k <= kLevels; ++k) {
      const double t = static_cast<double>(k) / kLevels;
      for (size_t j = 0; j < hs.size(); ++j) {
        hs[j].b = (1.0 - t) * b_full[j] + t * floor_b[j];
      }
      p = X_ref[i].head<2>();
      if (ProjectOntoHalfPlanes(hs, kSweeps, &p) <= kFeasTol) {
        break;
      }
    }
  }
}

void ConstraintProjection::AppendRoadHalfPlanes(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::vector<State>& X_ref) {
  if (reference_line_info == nullptr) {
    return;
  }
  const auto& reference_line = reference_line_info->reference_line();
  for (int i = 1; i <= horizon_; ++i) {
    const pnc::Vec2d xy(X_ref[i](0), X_ref[i](1));
    LateralBounds bounds;
    if (!ComputeLateralBounds(frame, reference_line_info, xy, i, &bounds)) {
      continue;
    }
    double min_l = bounds.motion_min;
    double max_l = bounds.motion_max;

    // 在 X_ref[i] 的投影点处把路沿线性化，让它和障碍物在同一个交集里求解。
    const pnc::PathPoint proj = reference_line.GetReferencePoint(xy.x(), xy.y());
    const Position o(proj.x(), proj.y());
    const Position n(-std::sin(proj.theta()), std::cos(proj.theta()));
    const Position p_ref = X_ref[i].head<2>();

    // 车道线是偏好，障碍物间距是安全约束：冲突时车道线退到障碍物要求的位置。
    for (const auto& h : step_half_planes_[i]) {
      const double along = h.n.dot(n);
      if (along > kLaneYieldNormalDot) {
        max_l = std::min(bounds.road_max, std::max(max_l, h.b - n.dot(o)));
      } else if (along < -kLaneYieldNormalDot) {
        min_l = std::max(bounds.road_min, std::min(min_l, -h.b - n.dot(o)));
      }
    }
    if (max_l < min_l) {
      const double mid = 0.5 * (max_l + min_l);
      min_l = max_l = mid;
    }
    // 路沿同样要过可达性：自车已压线时照搬边界，x 追不上。路沿不参与退让。
    const HalfPlane lower =
        ReachableHalfPlane(n, n.dot(o) + min_l, p_ref, i, kLatAccelLimit);
    const HalfPlane upper =
        ReachableHalfPlane(-n, -n.dot(o) - max_l, p_ref, i, kLatAccelLimit);
    step_half_planes_[i].push_back(lower);
    step_half_planes_[i].push_back(upper);
    step_relaxed_b_[i].push_back(lower.b);
    step_relaxed_b_[i].push_back(upper.b);
  }
}

void ConstraintProjection::BuildCollisionPolygons(
    const std::vector<State>& X_ref) {
  const auto& cc = config_.constraint_config();
  const double v = X_ref[0](3);
  const EgoFootprints ego =
      MakeEgoFootprints(truck_config_, X_ref, SpeedDependentLonMargin(cc, v),
                        SpeedDependentLatMargin(cc, v));
  // OCC 用另一套余量，有 OCC 障碍物时才建。
  EgoFootprints occ_ego;
  bool occ_ego_built = false;

  for (auto& obs : obstacles_) {
    obs.collision_polys.assign(horizon_ + 1, ConvexCollisionPoly());
    obs.geo_polys.assign(horizon_ + 1, ConvexCollisionPoly());
    if (obs.obstacle_ptr == nullptr) {
      continue;
    }
    const bool is_occ = obs.obstacle_ptr->is_occ();
    if (is_occ && !occ_ego_built) {
      occ_ego = MakeEgoFootprints(truck_config_, X_ref, kLonSafetyMarginOcc,
                                  kLatSafetyMarginOcc);
      occ_ego_built = true;
    }
    const EgoFootprints& fp = is_occ ? occ_ego : ego;

    // OCC 静止，直接用世界系感知多边形；求包只是非凸兜底，Minkowski 只支持凸。
    std::vector<PolyPoint> occ_hull;
    if (is_occ) {
      pnc::Polygon2d poly = obs.obstacle_ptr->polygon();
      if (poly.num_of_corners() >= 3 &&
          (poly.is_convex() || poly.ComputeConvexHull())) {
        for (const auto& c : poly.corners()) {
          occ_hull.emplace_back(c.x(), c.y());
        }
      }
    }
    const bool use_hull = occ_hull.size() >= 3;
    if (!use_hull && (obs.half_length < 1e-6 || obs.half_width < 1e-6)) {
      continue;
    }

    for (int i = 0; i <= horizon_; ++i) {
      if (use_hull) {
        obs.collision_polys[i] = MinkowskiSumConvex(occ_hull, fp.full[i]);
        obs.geo_polys[i] = MinkowskiSumConvex(occ_hull, fp.geo[i]);
        continue;
      }
      const std::vector<PolyPoint> box = BuildBoxCorners(
          obs.prediction[i](0), obs.prediction[i](1), obs.prediction[i](2),
          obs.half_length, obs.half_width);
      obs.collision_polys[i] = MinkowskiSumConvex(box, fp.full[i]);
      obs.geo_polys[i] = MinkowskiSumConvex(box, fp.geo[i]);
    }
  }
}

double ConstraintProjection::MaxPenetration(const std::vector<State>& X,
                                            const bool geo) const {
  double max_depth = 0.0;
  if (static_cast<int>(X.size()) != horizon_ + 1) {
    return max_depth;
  }
  for (const auto& obs : obstacles_) {
    const std::vector<ConvexCollisionPoly>& polys =
        geo ? obs.geo_polys : obs.collision_polys;
    if (static_cast<int>(polys.size()) != horizon_ + 1) {
      continue;
    }
    // 从 i=1 起：i=0 是固定初始状态，约束不施加在那里。
    for (int i = 1; i <= horizon_; ++i) {
      const ConvexCollisionPoly& poly = polys[i];
      if (!poly.valid) {
        continue;
      }
      const double d = SignedDistance(poly, X[i].head<2>());
      if (d < 0.0) {
        max_depth = std::max(max_depth, -d);
      }
    }
  }
  return max_depth;
}

}  // namespace planning
}  // namespace deepway
