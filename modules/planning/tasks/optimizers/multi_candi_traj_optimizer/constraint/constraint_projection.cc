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
// 无空间让行时从起点按此减速度后退
constexpr double kNoRoomRetreatDecel = 1.5;  // m/s^2
// 将切入的挤压车，车身净距低于此值才横向避让
constexpr double kClosingMinClear = 0.6;  // m
// 挤压车按当前横速超过此时间仍贴不上的，不算切入（L4-39426）
constexpr double kClosingContactTime = 5.0;  // s
// 将切入的挤压车贴上时，自车至少保留的跟车时距（L4-39551）
constexpr double kClosingHeadway = 0.5;  // s
// 并排挤压车按当前横速外推的最长时间（L4-42350）
constexpr double kSqueezeCloseTime = 3.0;  // s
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

// 转角速率上限由它换算：横向 jerk ≈ v²·δ̇/L。
constexpr double kLatJerkLimit = 1.0;  // m/s^3
// 回正时横向力减小，jerk 上限放宽到此值，并按实车方向盘回正速度封顶
constexpr double kUnwindLatJerkLimit = 3.0;     // m/s^3
constexpr double kUnwindSteerWheelRate = 500.0;  // deg/s

// 车身到边界的最小硬间距
constexpr double kRoadBoundsLimitBuffer = 0.3;  // m

// 硬边界仅在此时间内越界才拒绝候选，更远的步只约束
constexpr double kHardRejectTime = 3.0;  // s
// 车身到硬边界的间距，按起点车速在 Low 与 kHardBoundaryBuffer 间线性插值，低速
// 可通过锥桶与路沿的窄通道（L4-41503）。超出 kRoadBoundsLimitBuffer 部分不判拒。
constexpr double kHardBoundaryBuffer = 0.5;     // m
constexpr double kHardBoundaryBufferLow = 0.3;  // m
constexpr double kHardBufferLowSpeed = 1.0;     // m/s
constexpr double kHardBufferHighSpeed = 7.0;    // m/s
// 角点离硬边界超过此距离不建半平面
constexpr double kHardPlaneRange = 5.0;  // m
// 判绕行侧时，法向与参考线法向贴合度低于此值的硬边界半平面不计
constexpr double kHardLateralDot = 0.5;
// 只取种子包围盒外扩此距离内的边界折线
constexpr double kHardSearchMargin = 20.0;  // m

// 路宽足够时离地图路沿额外多留的距离，窄路按余量递减
constexpr double kRoadEdgeExtra = 0.2;  // m
// 多留之后参考点至少保留的横向活动范围
constexpr double kMinRoadCorridor = 0.2;  // m

// 避让时车身外缘最多越出车道线（或虚拟车道边线）多远。
constexpr double kAvoidOverLine = 0.5;  // m

// 车身与障碍物允许的重叠量，超过则拒绝候选
constexpr double kMaxBodyOverlap = 0.02;  // m

// 车速低于此值视为已停住，出口验收不查碰撞
constexpr double kStandstillSpeed = 0.1;  // m/s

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

// 参考点距碰撞多边形此范围内才建墙，预筛半径由其反推
constexpr double kConflictRange = 3.0;  // m

// 起点车速低于此值时，种子在目标正前/正后方的步不建横向墙。车速高时输出跟着种子
// 的节奏走，这些墙等于提前让，去掉会在贴边处多被拒（L4-38798）。
constexpr double kLonClearMaxSpeed = 15.0 / 3.6;  // m/s

// OCC 的安全余量：静止且轮廓来自感知多边形，无需跟车距离
constexpr double kLonSafetyMarginOcc = 1.0;  // m
constexpr double kLatSafetyMarginOcc = 0.3;  // m

// 静止小目标的横向余量比车辆少这么多
constexpr double kSmallLatMarginCut = 0.4;  // m

// 预测全程低于这个速度算静止
constexpr double kStationarySpeed = 0.5;  // m/s

// 逐步剪枝在 kConflictRange 反推的半径之外再留的余量。
constexpr double kStepPruneDriftMargin = 5.0;  // m

// 复用上一步碰撞多边形所允许的容差
constexpr double kPolyReuseHeadingTol = 5e-4;  // rad
constexpr double kPolyReusePoseEps = 1e-9;  // m^2
constexpr double kPolyReuseRearTol = 0.02;  // m

// 车道线为障碍物让位所需的法向贴合度，更斜的墙语义为跟随，应减速
constexpr double kLaneYieldNormalDot = 0.9;

// 起点已有越界（路沿、车道线）的恢复：按种子路程收回，路程取起点车速行驶
// kRoadReturnTime 与 kRoadReturnDist 中较大者（L4-41502）。
constexpr double kRoadReturnTime = 2.0;   // s
constexpr double kRoadReturnDist = 15.0;  // m

// 牵引车轮廓相对后轴沿道路法向的最大伸出，psi 为车身与道路的夹角
void TractorLateralReach(const pnc::TruckConfig& truck, const double psi,
                         double* const left, double* const right) {
  const auto& cfg = truck.tractor_config();
  const double front = 0.5 * cfg.length() + cfg.rear_axle_to_center();
  const double rear = 0.5 * cfg.length() - cfg.rear_axle_to_center();
  const double half_w = 0.5 * cfg.width();
  const double sn = std::sin(psi);
  const double cs = std::abs(std::cos(psi));
  *left = (sn >= 0.0 ? front * sn : rear * -sn) + half_w * cs;
  *right = (sn <= 0.0 ? front * -sn : rear * sn) + half_w * cs;
}

// 选路沿基准车道线的门槛：允许超出车道边线的量，以及往前必须还剩的长度。
constexpr double kLaneRefLateralMargin = 0.5;    // m
constexpr double kLaneRefMinRemainLength = 30.0; // m

}  // namespace

void ConstraintProjection::Init(const MultiCandiTrajOptimizerConfig& config) {
  truck_config_ = pnc::TruckConfigProvider::GetConfig();
  config_ = config;
  selector_.Init(config);
  horizon_ = config_.horizon();
  dt_ = config_.time_step();
  
  double acc_min = FLAGS_longitudinal_acceleration_lower_bound - 0.5;
  // 只取查表值：GetMaxAcceleration 会被控制写回，再加 0.5 会逐帧累积
  double acc_max = pnc::TruckStateProvider::GetMaxAccelerationCapacity() + 0.5;
  ADEBUG << "ConstraintProjection Init: acc_min=" << acc_min
         << ", acc_max=" << acc_max;
  double steer_ratio = truck_config_.tractor_config().steer_ratio();
  double steer_limit = 950.0 / 180.0 * M_PI / steer_ratio;
  kappa_max_ =
      std::tan(steer_limit) / truck_config_.tractor_config().wheel_base();
  ADEBUG << "ConstraintProjection Init: steer_limit=" << steer_limit << " rad ("
         << steer_limit * steer_ratio * 180.0 / M_PI
         << " deg at wheel), equivalent kappa: " << kappa_max_;

  u_min_ << acc_min, -steer_limit;
  u_max_ << acc_max, steer_limit;

  // 制动按舒适 jerk 增大；未配置或非负时视为瞬时到位
  brake_jerk_ = FLAGS_comfortable_longitudinal_jerk_lower_bound < 0.0
                    ? FLAGS_comfortable_longitudinal_jerk_lower_bound
                    : -std::numeric_limits<double>::infinity();}

void ConstraintProjection::BrakeProfile(const double v0, const double a0,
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

void ConstraintProjection::ControlBounds(const Control& u_prev, const double v,
                                         Control* const lo,
                                         Control* const hi) const {
  *lo = u_min_;
  *hi = u_max_;
  // 显式加入 v_next >= 0，避免静止时保留负加速度、靠速度截断形成无法起步的
  // 平坦区。
  (*lo)(0) = std::max((*lo)(0), -v / dt_);
  // 车速下限仅防除零
  const double wheel_base = truck_config_.tractor_config().wheel_base();
  const double v2 = std::max(v * v, 1.0);
  const double max_step = kLatJerkLimit * wheel_base * dt_ / v2;
  const double unwind_step =
      std::min(kUnwindLatJerkLimit * wheel_base * dt_ / v2,
               kUnwindSteerWheelRate / 180.0 * M_PI /
                   truck_config_.tractor_config().steer_ratio() * dt_);
  // 朝 0 一侧为回正，按回正步长放宽，最多到 0
  const double steer = u_prev(1);
  double lo_steer = steer - max_step;
  double hi_steer = steer + max_step;
  if (steer > 0.0) {
    lo_steer = std::min(lo_steer, std::max(steer - unwind_step, 0.0));
  } else if (steer < 0.0) {
    hi_steer = std::max(hi_steer, std::min(steer + unwind_step, 0.0));
  }
  // Lateral jerk alone permits excessive steering changes at low speed.
  // Always enforce the vehicle's mechanical steering-wheel rate limit.
  const double mechanical_step =
      truck_config_.tractor_config().max_steer_angle_rate() / 180.0 * M_PI /
      truck_config_.tractor_config().steer_ratio() * dt_;
  lo_steer = std::max(lo_steer, steer - mechanical_step);
  hi_steer = std::min(hi_steer, steer + mechanical_step);
  (*lo)(1) = pnc::Clamp(lo_steer, u_min_(1), u_max_(1));
  (*hi)(1) = pnc::Clamp(hi_steer, u_min_(1), u_max_(1));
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
  // 半平面通常 2~4 条，角度分散，几轮循环投影即可
  constexpr int kMaxSweeps = 8;
  constexpr double kFeasTol = 1e-3;
  for (int i = 1; i <= horizon_; ++i) {
    const std::vector<HalfPlane>* planes = &step_half_planes_[i];
    if (i < static_cast<int>(step_hard_planes_.size()) &&
        !step_hard_planes_[i].empty()) {
      plane_buffer_ = step_half_planes_[i];
      plane_buffer_.insert(plane_buffer_.end(), step_hard_planes_[i].begin(),
                           step_hard_planes_[i].end());
      planes = &plane_buffer_;
    }
    if (planes->empty()) {
      continue;
    }
    Position p = admm_data->z_x[i].head<2>();
    const double residual = ProjectOntoHalfPlanes(*planes, kMaxSweeps, &p);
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
    Frame* const frame, const pnc::Vec2d& xy_point,
    const double margin) const {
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
    if (sl.l() > lane_left + margin || sl.l() < -lane_right - margin) {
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
    const pnc::Vec2d& xy_point, const double ego_heading, const int step,
    LateralBounds* const bounds) const {
  if (frame == nullptr || reference_line_info == nullptr || bounds == nullptr ||
      !std::isfinite(xy_point.x()) || !std::isfinite(xy_point.y()) ||
      !std::isfinite(ego_heading)) {
    return false;
  }
  const auto& reference_line = reference_line_info->reference_line();

  // 横向量均以查询点在本参考线上的投影点为原点；路宽优先取物理车道中心线
  const pnc::PathPoint proj =
      reference_line.GetReferencePoint(xy_point.x(), xy_point.y());
  const pnc::Vec2d proj_xy(proj.x(), proj.y());
  const auto lane_info =
      FindLaneCenterReferenceLine(frame, proj_xy, kLaneRefLateralMargin);
  pnc::SLPoint proj_sl;
  const bool has_lane =
      lane_info != nullptr &&
      lane_info->reference_line().XYToSL(proj_xy, &proj_sl);
  const ReferenceLine& road_line = has_lane ? lane_info->reference_line()
                                            : reference_line;
  // 只有地图车道给出的路宽才是真路沿，编队虚拟线的路宽是设定值
  const bool road_from_map =
      road_line.platoon_property().type ==
      PlatooningRefLineProperty::Type::LANE_CENTER_LINE;
  // 避让上限按查询点真正所在的车道算。带余量查找时自车车道优先，已进相邻车道
  // 0.5 m 内的点仍算自车车道，上限会多出一整条车道（L4-43068）
  std::shared_ptr<ReferenceLineInfo> cap_info = lane_info;
  pnc::SLPoint cap_sl = proj_sl;
  if (has_lane) {
    const auto inside = FindLaneCenterReferenceLine(frame, proj_xy, 0.0);
    pnc::SLPoint inside_sl;
    if (inside != nullptr && inside != lane_info &&
        inside->reference_line().XYToSL(proj_xy, &inside_sl)) {
      cap_info = inside;
      cap_sl = inside_sl;
    }
  }
  const ReferenceLine& cap_line =
      has_lane ? cap_info->reference_line() : reference_line;

  // 固定航向，后轴点沿参考线法向平移 delta；各采样点给出的 delta 区间求交即可行
  // 区间。
  const Position n_ref(-std::sin(proj.theta()), std::cos(proj.theta()));
  const Position o(proj.x(), proj.y());
  // proj 即投影点，法向投影即 l
  const double ref_l = n_ref.dot(Position(xy_point.x(), xy_point.y()) - o);
  if (!std::isfinite(ref_l)) {
    return false;
  }
  bounds->ref_l = ref_l;
  bounds->proj_point = o;
  bounds->proj_normal = n_ref;
  bounds->road_from_map = road_from_map;

  // 真路沿按四个车身角点收边界，覆盖斜行和变宽路段；虚拟线路宽仅半条车道，按
  // 轮廓包络会得到空集，只按参考点扣硬间距。
  const auto& tractor = truck_config_.tractor_config();
  const double center_offset = tractor.rear_axle_to_center();
  const std::vector<PolyPoint> corners = BuildBoxCorners(
      xy_point.x() + center_offset * std::cos(ego_heading),
      xy_point.y() + center_offset * std::sin(ego_heading), ego_heading,
      0.5 * tractor.length(), 0.5 * tractor.width());
  std::vector<PolyPoint> samples;
  if (road_from_map) {
    samples = corners;
  } else {
    samples.emplace_back(xy_point.x(), xy_point.y());
  }
  double delta_min = -std::numeric_limits<double>::infinity();
  double delta_max = std::numeric_limits<double>::infinity();
  // 右转车道右路沿常偏外，右侧改用车道线、不留硬间距；单独计算，最终不比种子
  // 更紧。
  double turn_min = delta_min;
  double turn_max = delta_max;
  bool tightened = false;
  for (const auto& corner : samples) {
    pnc::SLPoint corner_sl;
    if (!road_line.XYToSL(pnc::Vec2d(corner.x(), corner.y()), &corner_sl)) {
      return false;
    }
    double left_width = 0.0;
    double right_width = 0.0;
    if (!road_line.GetRoadWidth(corner_sl.s(), &left_width, &right_width) ||
        !std::isfinite(left_width) || !std::isfinite(right_width)) {
      return false;
    }
    const pnc::PathPoint corner_proj =
        road_line.GetReferencePoint(corner_sl.s());
    const Position n_road(-std::sin(corner_proj.theta()),
                          std::cos(corner_proj.theta()));
    const double scale = n_road.dot(n_ref);
    // 两条参考线在此处近乎正交说明匹配错车道，不能用该边界生成约束。
    if (std::abs(scale) < kLaneYieldNormalDot) {
      return false;
    }
    // 左右宽度已扣好间距，这里只换算成参考点的平移区间。
    const auto shift_range = [&](double left_w, double right_w, double* lo,
                                 double* hi) {
      *lo = (-right_w - corner_sl.l()) / scale;
      *hi = (left_w - corner_sl.l()) / scale;
      if (*lo > *hi) {
        std::swap(*lo, *hi);
      }
    };
    double lo = 0.0;
    double hi = 0.0;
    shift_range(left_width - kRoadBoundsLimitBuffer,
                right_width - kRoadBoundsLimitBuffer, &lo, &hi);
    delta_min = std::max(delta_min, lo);
    delta_max = std::min(delta_max, hi);

    pnc::LaneType lane_type;
    double lane_left = 0.0;
    double lane_right = 0.0;
    const bool has_lane_width =
        road_from_map &&
        road_line.GetLaneWidth(corner_sl.s(), &lane_left, &lane_right);
    if (has_lane_width && road_line.GetLaneType(corner_sl.s(), &lane_type) &&
        lane_type == pnc::LaneType::LAT_RIGHT_TURN_LANE &&
        lane_right < right_width) {
      tightened = true;
      shift_range(left_width - kRoadBoundsLimitBuffer, lane_right, &lo, &hi);
    }
    turn_min = std::max(turn_min, lo);
    turn_max = std::min(turn_max, hi);
  }
  // 车身外缘出车道线 kAvoidOverLine 为止，只有地图车道才收。
  double lane_cap_min = -std::numeric_limits<double>::infinity();
  double lane_cap_max = std::numeric_limits<double>::infinity();
  if (road_from_map) {
    for (const auto& corner : samples) {
      pnc::SLPoint corner_sl;
      double lane_left = 0.0;
      double lane_right = 0.0;
      if (!cap_line.XYToSL(pnc::Vec2d(corner.x(), corner.y()), &corner_sl) ||
          !cap_line.GetLaneWidth(corner_sl.s(), &lane_left, &lane_right)) {
        continue;
      }
      const pnc::PathPoint corner_proj =
          cap_line.GetReferencePoint(corner_sl.s());
      const double scale = Position(-std::sin(corner_proj.theta()),
                                    std::cos(corner_proj.theta()))
                               .dot(n_ref);
      if (std::abs(scale) < kLaneYieldNormalDot) {
        continue;
      }
      double lo = (-lane_right - kAvoidOverLine - corner_sl.l()) / scale;
      double hi = (lane_left + kAvoidOverLine - corner_sl.l()) / scale;
      if (lo > hi) {
        std::swap(lo, hi);
      }
      lane_cap_min = std::max(lane_cap_min, lo);
      lane_cap_max = std::min(lane_cap_max, hi);
    }
  }
  // 只有编队虚拟线时，按车身四角再收一层真实软边界，与虚拟车道取更紧者；领航车
  // 已压过边界处不收。硬边界另按真实折线建。
  if (!road_from_map && road_line.HasRoadBoundary()) {
    const double leader_half_width =
        0.5 * std::max(tractor.width(), truck_config_.trailer_config().width());
    for (const auto& corner : corners) {
      pnc::SLPoint corner_sl;
      double left_width = 0.0;
      double right_width = 0.0;
      pnc::RoadBoundaryPointType left_type = pnc::ROAD_BOUNDARY_TYPE_NONE;
      pnc::RoadBoundaryPointType right_type = pnc::ROAD_BOUNDARY_TYPE_NONE;
      if (!road_line.XYToSL(pnc::Vec2d(corner.x(), corner.y()), &corner_sl) ||
          !road_line.GetRoadBoundary(corner_sl.s(), &left_width, &right_width,
                                     &left_type, &right_type)) {
        continue;
      }
      const pnc::PathPoint corner_proj =
          road_line.GetReferencePoint(corner_sl.s());
      const double scale = Position(-std::sin(corner_proj.theta()),
                                    std::cos(corner_proj.theta()))
                               .dot(n_ref);
      if (std::abs(scale) < kLaneYieldNormalDot) {
        continue;
      }
      const bool use_left = std::isfinite(left_width) &&
                            !IsHardRoadBoundary(left_type) &&
                            left_width >= leader_half_width;
      const bool use_right = std::isfinite(right_width) &&
                             !IsHardRoadBoundary(right_type) &&
                             right_width >= leader_half_width;
      const double left_l =
          use_left ? left_width - kRoadBoundsLimitBuffer
                   : std::numeric_limits<double>::infinity();
      const double right_l =
          use_right ? -(right_width - kRoadBoundsLimitBuffer)
                    : -std::numeric_limits<double>::infinity();
      double lo = (right_l - corner_sl.l()) / scale;
      double hi = (left_l - corner_sl.l()) / scale;
      if (lo > hi) {
        std::swap(lo, hi);
      }
      delta_min = std::max(delta_min, lo);
      delta_max = std::min(delta_max, hi);
    }
  }
  if (tightened) {
    delta_min = std::max(delta_min, std::min(turn_min, 0.0));
    delta_max = std::min(delta_max, std::max(turn_max, 0.0));
  }
  bounds->road_min = ref_l + delta_min;
  bounds->road_max = ref_l + delta_max;
  bounds->motion_max = bounds->road_max;
  bounds->motion_min = bounds->road_min;
  // 右转车道右侧认车道线，不多留。
  bounds->road_extra =
      road_from_map && !tightened
          ? pnc::Clamp(0.5 * (delta_max - delta_min - kMinRoadCorridor), 0.0,
                       kRoadEdgeExtra)
          : 0.0;

  // 避让上限：领航车车身在车道内时按车道线收，已出车道时每侧取车道与虚拟车道
  // 外扩后较宽者。
  bool leader_inside_lane = road_from_map;
  if (has_lane) {
    double lane_left = 0.0;
    double lane_right = 0.0;
    double lead_left = 0.0;
    double lead_right = 0.0;
    cap_line.GetLaneWidth(cap_sl.s(), &lane_left, &lane_right);
    TractorLateralReach(
        truck_config_,
        proj.theta() - cap_line.GetReferencePoint(cap_sl.s()).theta(),
        &lead_left, &lead_right);
    leader_inside_lane = cap_sl.l() + lead_left <= lane_left &&
                         cap_sl.l() - lead_right >= -lane_right;
  }
  double avoid_min = lane_cap_min;
  double avoid_max = lane_cap_max;
  if (!leader_inside_lane) {
    // 虚拟车道就是本参考线的车道宽，车身按相对本参考线的航向折回参考点。
    double virt_left = 0.0;
    double virt_right = 0.0;
    double reach_left = 0.0;
    double reach_right = 0.0;
    reference_line.GetLaneWidth(proj.s(), &virt_left, &virt_right);
    TractorLateralReach(truck_config_, ego_heading - proj.theta(), &reach_left,
                        &reach_right);
    const double virt_min = reach_right - virt_right - kAvoidOverLine - ref_l;
    const double virt_max = virt_left + kAvoidOverLine - reach_left - ref_l;
    avoid_min = road_from_map ? std::min(avoid_min, virt_min) : virt_min;
    avoid_max = road_from_map ? std::max(avoid_max, virt_max) : virt_max;
  }
  // 路沿更紧时以路沿为准；不比查询点更紧
  const double cap_min = std::max(avoid_min, delta_min);
  const double cap_max = std::min(avoid_max, delta_max);
  bounds->avoid_min = ref_l + std::min(0.0, cap_min);
  bounds->avoid_max = ref_l + std::max(0.0, cap_max);
  bounds->avoid_out_min = std::max(0.0, cap_min);
  bounds->avoid_out_max = std::max(0.0, -cap_max);

  // 决策层未允许变道：参考点收进车道线内，车身仍可压线避让
  if (!has_eudm_decision_ || eudm_allow_cross_lane_ || !has_lane) {
    return true;
  }
  double lane_left = 0.0;
  double lane_right = 0.0;
  if (!lane_info->reference_line().GetLaneWidth(proj_sl.s(), &lane_left,
                                                &lane_right)) {
    return true;
  }
  // 自车已压出车道线时起点放宽，再按路沿恢复曲线收回车道内
  const double lane_max = lane_left - proj_sl.l();
  const double lane_min = -lane_right - proj_sl.l();
  const double keep = RecoveryDecay(step);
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
  // 逐步航向变化上限取自行车模型极限 dθ = v·dt·κ_max，与转向限幅同源。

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
          std::max(0.0, X_ref[i - 1](3)) * config_.time_step() * kappa_max_;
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

void ConstraintProjection::CutInSteps(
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

int ConstraintProjection::CrossingStep(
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

bool ConstraintProjection::RawEdgeL(const ReferenceLine& ref_line,
                                    const ConstraintObstacle& obs,
                                    const int step, pnc::PathPoint* const pose,
                                    double* const s,
                                    double* const edge_l) const {
  *pose = obs.obstacle_ptr->GetPointAtTime(selector_.pred_t0() + step * dt_)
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

double ConstraintProjection::LonGapAt(const ConstraintObstacle& obs,
                                      const std::vector<State>& X_ref,
                                      const int step) const {
  const auto& geo = footprints_.fp[kVehicle].geo;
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

ConstraintProjection::ObsKinematics ConstraintProjection::Kinematics(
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

double ConstraintProjection::TrustTime(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const ConstraintObstacle& obs, const ObsKinematics& kin) const {
  // 挤压车、静止目标和当前已在自车路径上的，全程可信（L4-38731）
  if (obs.treatment.squeeze || IsStationary(obs) || kin.lat_gap <= 0.0) {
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

bool ConstraintProjection::StaysAhead(const ObsKinematics& kin) const {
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

int ConstraintProjection::PassAheadStep(const ObsKinematics& kin) const {
  const int last = std::min(horizon_, static_cast<int>(kFasterPassTime / dt_));
  for (int i = 1; i <= last; ++i) {
    if (kin.lon_gap[i] > kin.lon_margin) {
      return i;
    }
  }
  return -1;
}

bool ConstraintProjection::IsClosingCutIn(const ConstraintObstacle& obs,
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

bool ConstraintProjection::IsStoppedInPath(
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

bool ConstraintProjection::IsSlowOvertake(const ConstraintObstacle& obs,
                                          const ObsKinematics& kin,
                                          const int entry_step) const {
  if (obs.vulnerable() || IsStationary(obs) || kin.dv > -kSlowOvertakeMinDv ||
      kin.closing_speed > 0.0 || kin.approach_speed > 0.0 || entry_step >= 0) {
    return false;
  }
  const bool held = prev_slow_overtakers_ != nullptr &&
                    prev_slow_overtakers_->count(obs.obstacle_ptr->id()) > 0;
  return kin.lat_gap >= (held ? kSlowOvertakeKeepGap : kSlowOvertakeMinGap);
}

double ConstraintProjection::SideClosingSpeed(const ConstraintObstacle& obs,
                                              const ObsKinematics& kin,
                                              const State& x0,
                                              const int side) {
  // 仅当它在绕行侧的另一侧时计入：车身相撞时可能换边
  const Position n0(-std::sin(x0(2)), std::cos(x0(2)));
  const Position to_obs = obs.prediction[0].head<2>() - x0.head<2>();
  return side * n0.dot(to_obs) < 0.0 ? kin.closing_speed : 0.0;
}

double ConstraintProjection::MinGapWhenBraking(const ObsKinematics& kin,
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

int ConstraintProjection::WorstConflictStep(
    const std::vector<ConvexCollisionPoly>& polys,
    const std::vector<State>& X_ref, double* const worst_penetration,
    const std::vector<char>* const skip, int* const first_step,
    int* const conflict_steps) const {
  int worst_idx = -1;
  int first = -1;
  int count = 0;
  double worst = kConflictDeadBand;
  const bool has_skip =
      skip != nullptr && skip->size() == polys.size();
  // 从 i=1 起，i=0 为固定初始状态
  for (int i = 1; i <= horizon_; ++i) {
    if (has_skip && (*skip)[i] != 0) {
      continue;
    }
    const double penetration = -SignedDistance(polys[i], X_ref[i].head<2>());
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

int ConstraintProjection::SeedOverlapStep(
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

bool ConstraintProjection::SeedMovesToward(const std::vector<State>& X_ref,
                                           const int step, const int dir) {
  const Position n0(-std::sin(X_ref[0](2)), std::cos(X_ref[0](2)));
  for (int i = 1; i <= step; ++i) {
    if (dir * n0.dot(X_ref[i].head<2>() - X_ref[0].head<2>()) >
        kSeedTowardTol) {
      return true;
    }
  }
  return false;
}

double ConstraintProjection::LateralGapAtStart(const ConstraintObstacle& obs,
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

ObstacleTreatment ConstraintProjection::DecideTreatment(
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
      WorstConflictStep(obs.geo_polys, X_ref, &worst_penetration, nullptr,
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
        WorstConflictStep(obs.collision_polys, X_ref, &crowding, &skip,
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
  if (static_cast<int>(step_bounds_ok_.size()) != horizon_ + 1 ||
      !step_bounds_ok_[worst_idx]) {
    return no_geometry();
  }
  const LateralBounds bounds = RecoveredBounds(worst_idx);

  // 绕行需留舒适余量，不只留硬间距
  double margin =
      SpeedDependentLatMargin(config_.constraint_config(), X_ref[0](3),
                              obs.vulnerable(), obs.large());
  if (IsStaticSmall(obs)) {
    margin = std::max(0.0, margin - kSmallLatMarginCut);
  }
  const double pass_half_width =
      0.5 * truck_config_.tractor_config().width() + margin;

  // 从障碍物某一侧过去，自车参考点需要到达的横向位置。
  const double need_l_left = sl_boundary.end_l() + pass_half_width;
  const double need_l_right = sl_boundary.start_l() - pass_half_width;
  // 避让上限无论有无地图都判，无图时为虚拟车道外扩
  out.side_min = std::max(bounds.motion_min, bounds.avoid_min);
  out.side_max = std::min(bounds.motion_max, bounds.avoid_max);
  // 挤压车：路沿按多留后计算，放不下余量时提前减速退到其后方
  if (out.squeeze) {
    double extra_lo = 0.0;
    double extra_hi = 0.0;
    ExtraEdges(worst_idx, bounds, &extra_lo, &extra_hi);
    out.side_min = std::max(out.side_min, extra_lo);
    out.side_max = std::min(out.side_max, extra_hi);
  }
  // 计入真实硬边界：路宽层只扣 0.3 m，硬边界另按车身四角留间距，不计会误判可通过
  // （L4-41503）。
  double hard_lo = 0.0;
  double hard_hi = 0.0;
  HardLateralRange(worst_idx, X_ref[worst_idx].head<2>(), bounds, &hard_lo,
                   &hard_hi);
  out.side_min = std::max(out.side_min, hard_lo);
  out.side_max = std::min(out.side_max, hard_hi);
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
  const int pass_step =
      !side_feasible && out.faster && !body_conflict &&
              !SeedMovesToward(X_ref, worst_idx, -out.side)
          ? PassAheadStep(kin)
          : -1;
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
  } else if (!body_conflict && IsSlowOvertake(obs, kin, entry_step)) {
    // 正被超的慢车：对它的余量压到当前净距，横向守住当前位置，不往路沿靠，也不
    // 减速退到它后面（L4-43359）。
    out.action = Action::kPass;
    out.reason = Reason::kSlowOvertake;
    out.lat.hold = true;
    out.lat.pure = true;
    out.lat.stay = true;
    out.lat.no_edge_extra = true;
    ADEBUG << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id()
           << " is slower by " << -kin.dv << "m/s, lat_gap=" << kin.lat_gap
           << "m, need_l=" << out.need_l << " bounds=[" << out.side_min << ","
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
      out.action = !body_conflict && IsStationary(obs) ? Action::kPass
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

// 约束硬度：路沿 > 车身硬间距 > 障碍物舒适余量、路沿多留层 > 保持车道。后两级
// 分别由 AppendRoadHalfPlanes 和 RelaxInfeasibleSteps 退让，路沿硬间距不退。
void ConstraintProjection::BuildStepConstraints(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::vector<State>& X_ref) {
  step_half_planes_.assign(horizon_ + 1, {});
  step_relaxed_b_.assign(horizon_ + 1, {});
  step_obstacle_planes_.assign(horizon_ + 1, 0);
  step_squeeze_planes_.assign(horizon_ + 1, {});
  step_squeeze_yield_.assign(horizon_ + 1, 0);
  infeasible_steps_ = 0;
  worst_infeasibility_ = 0.0;
  initial_road_violation_.setZero();
  initial_extra_violation_.setZero();
  road_too_narrow_steps_ = 0;
  bound_missing_steps_ = 0;
  lane_dropped_step_ = -1;
  road_dropped_step_ = -1;
  avoid_dropped_min_step_ = -1;
  avoid_dropped_max_step_ = -1;
  step_bounds_.assign(horizon_ + 1, LateralBounds());
  step_bounds_ok_.assign(horizon_ + 1, 0);
  stop_ids_.clear();
  slow_overtakers_.clear();
  step_road_.assign(horizon_ + 1, StepRoadBound());
  hard_sides_.clear();
  step_hard_planes_.assign(horizon_ + 1, {});
  recovery_s_.clear();
  if (static_cast<int>(X_ref.size()) != horizon_ + 1) {
    AERROR << "BuildStepConstraints: X_ref size mismatch, expected "
           << horizon_ + 1 << " got " << X_ref.size();
    return;
  }
  recovery_dist_ =
      std::max(kRoadReturnTime * std::max(0.0, X_ref[0](3)), kRoadReturnDist);
  hard_buffer_ =
      kHardBoundaryBufferLow +
      (kHardBoundaryBuffer - kHardBoundaryBufferLow) *
          pnc::Clamp((X_ref[0](3) - kHardBufferLowSpeed) /
                         (kHardBufferHighSpeed - kHardBufferLowSpeed),
                     0.0, 1.0);
  // 自车从起点按 jerk 制动到停的路程，用于判断能否刹住；full 按最大减速度
  const double v0 = std::max(0.0, X_ref[0](3));
  const double a0 = frame != nullptr ? frame->planning_start_point().a() : 0.0;
  const auto steps_to_stop = [&](const double decel) {
    const double ramp =
        std::isfinite(brake_jerk_) ? (std::max(a0, 0.0) + decel) / -brake_jerk_
                                   : 0.0;
    return horizon_ + static_cast<int>(std::ceil((v0 / decel + ramp) / dt_));
  };
  std::vector<double> acc;
  BrakeProfile(v0, a0, kLonDecelLimit, steps_to_stop(kLonDecelLimit), &acc,
               &brake_s_, &brake_v_);
  BrakeProfile(v0, a0, -acc_min(), steps_to_stop(-acc_min()), &acc,
               &brake_s_full_, &brake_v_full_);
  recovery_s_.assign(horizon_ + 1, 0.0);
  for (int i = 1; i <= horizon_; ++i) {
    recovery_s_[i] = recovery_s_[i - 1] +
                     (X_ref[i].head<2>() - X_ref[i - 1].head<2>()).norm();
  }

  BuildCollisionPolygons(X_ref);
  MarkSqueezing(frame, X_ref);

  ego_l_ = 0.0;
  if (reference_line_info != nullptr) {
    pnc::SLPoint sl;
    if (reference_line_info->reference_line().XYToSL(
            pnc::Vec2d(X_ref[0](0), X_ref[0](1)), &sl)) {
      ego_l_ = sl.l();
      LateralBounds bounds;
      const bool start_bounds_ok = ComputeLateralBounds(
          frame, reference_line_info, pnc::Vec2d(X_ref[0](0), X_ref[0](1)),
          X_ref[0](2), 0, &bounds);
      if (start_bounds_ok) {
        double lo = bounds.road_min;
        double hi = bounds.road_max;
        if (hi < lo) {
          lo = hi = 0.5 * (lo + hi);
          if (bounds.road_from_map) {
            ++road_too_narrow_steps_;
          }
        }
        initial_road_violation_ << std::max(0.0, lo - bounds.ref_l),
            std::max(0.0, bounds.ref_l - hi);
        // 多留层单独记录，起点在其中时只放宽该层，硬边界不放宽
        initial_extra_violation_
            << std::max(0.0, lo + bounds.road_extra - bounds.ref_l) -
                   initial_road_violation_(0),
            std::max(0.0, bounds.ref_l - hi + bounds.road_extra) -
                initial_road_violation_(1);
      }
    }
  }

  // 种子越出避让上限超过硬间距的一侧，从该步起停用上限、只留路沿；自车尚未进入
  // 参考线所在车道时（跟领航车换道）从第 0 步停用。
  for (int i = 0; i <= horizon_ && reference_line_info != nullptr; ++i) {
    LateralBounds& b = step_bounds_[i];
    if (!ComputeLateralBounds(frame, reference_line_info,
                              pnc::Vec2d(X_ref[i](0), X_ref[i](1)),
                              X_ref[i](2), i, &b)) {
      continue;
    }
    step_bounds_ok_[i] = 1;
    if (avoid_dropped_min_step_ < 0 &&
        b.avoid_out_min > kRoadBoundsLimitBuffer) {
      avoid_dropped_min_step_ = i;
    }
    if (avoid_dropped_max_step_ < 0 &&
        b.avoid_out_max > kRoadBoundsLimitBuffer) {
      avoid_dropped_max_step_ = i;
    }
    if (avoid_dropped_min_step_ >= 0) {
      b.avoid_min = std::min(b.ref_l, b.road_min);
    }
    if (avoid_dropped_max_step_ >= 0) {
      b.avoid_max = std::max(b.ref_l, b.road_max);
    }
  }
  if (avoid_dropped_min_step_ >= 0 || avoid_dropped_max_step_ >= 0) {
    ADEBUG << "[MultiCandiOpt] seed leaves the avoid cap, dropped right@"
           << avoid_dropped_min_step_ << " left@" << avoid_dropped_max_step_;
  }

  // 硬边界单独一组，先按种子建，求解器再按当前轨迹重建；判绕行侧需要，故在
  // 障碍物决策前。
  PrepareHardBoundary(reference_line_info, X_ref);
  UpdateHardBoundaryPlanes(X_ref);

  Eigen::MatrixXd tx_ref(1, horizon_ + 1), ty_ref(1, horizon_ + 1);
  for (int i = 0; i <= horizon_; ++i) {
    tx_ref(0, i) = std::cos(X_ref[i](2));
    ty_ref(0, i) = std::sin(X_ref[i](2));
  }

  for (auto& obs : obstacles_) {
    if (obs.obstacle_ptr == nullptr ||
        static_cast<int>(obs.collision_polys.size()) != horizon_ + 1 ||
        static_cast<int>(obs.geo_polys.size()) != horizon_ + 1) {
      continue;
    }
    obs.treatment = DecideTreatment(frame, reference_line_info, obs, X_ref,
                                    tx_ref, ty_ref);
    const ObstacleTreatment& treat = obs.treatment;
    ADEBUG << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id() << " treat="
           << ObstacleTreatment::Name(treat.action) << "/"
           << (treat.side > 0 ? "left" : treat.side < 0 ? "right" : "-")
           << " why=" << ObstacleTreatment::Name(treat.reason)
           << " squeeze=" << treat.squeeze
           << " steps=" << treat.first_step << "-" << treat.worst_step << "/"
           << treat.conflict_steps << " depth=" << treat.depth
           << " dv=" << treat.dv << " need_l=" << treat.need_l << " side=["
           << treat.side_min << "," << treat.side_max << "] faster="
           << treat.faster << " close=" << treat.lat.push_speed;
    if (treat.action == ObstacleTreatment::Action::kStop) {
      stop_ids_.push_back(obs.obstacle_ptr->id());
    }
    if (treat.reason == ObstacleTreatment::Reason::kSlowOvertake) {
      slow_overtakers_.push_back(obs.obstacle_ptr->id());
    }
    // 让行时 EUDM 推演中对方让行的假设不成立；挤压车已换为原始预测
    if (treat.action == ObstacleTreatment::Action::kYield && !treat.squeeze) {
      UseRawPrediction(&obs);
    }
    AppendObstacleHalfPlanes(obs, X_ref);
  }

  // 路沿两条追加在最后，之前的均为障碍物墙
  for (int i = 0; i <= horizon_; ++i) {
    step_obstacle_planes_[i] = static_cast<int>(step_half_planes_[i].size());
  }
  AppendRoadHalfPlanes(frame, reference_line_info, X_ref);
  RelaxInfeasibleSteps(X_ref);
}

double ConstraintProjection::MaxWallViolation(
    const std::vector<State>& X, std::vector<double>* const step_viol) const {
  double max_viol = 0.0;
  if (step_viol != nullptr) {
    step_viol->assign(X.size(), 0.0);
  }
  if (static_cast<int>(X.size()) != horizon_ + 1 ||
      static_cast<int>(step_obstacle_planes_.size()) != horizon_ + 1) {
    return max_viol;
  }
  for (int i = 1; i <= horizon_; ++i) {
    const auto& hs = step_half_planes_[i];
    const int n =
        std::min(step_obstacle_planes_[i], static_cast<int>(hs.size()));
    for (int j = 0; j < n; ++j) {
      const double v = hs[j].b - hs[j].n.dot(X[i].head<2>());
      if (v > 0.0) {
        max_viol = std::max(max_viol, v);
        if (step_viol != nullptr) {
          (*step_viol)[i] = std::max((*step_viol)[i], v);
        }
      }
    }
  }
  return max_viol;
}

bool ConstraintProjection::ShapeReference(
    std::vector<State>* const X_ref) const {
  if (X_ref == nullptr || static_cast<int>(X_ref->size()) != horizon_ + 1 ||
      static_cast<int>(step_squeeze_planes_.size()) != horizon_ + 1) {
    return false;
  }
  constexpr int kSweeps = 8;
  constexpr double kMinShift = 1e-3;  // m
  std::vector<HalfPlane> hs;
  int first = -1;
  int worst = -1;
  double max_shift = 0.0;
  for (int i = 1; i <= horizon_; ++i) {
    hs.clear();
    for (const int j : step_squeeze_planes_[i]) {
      hs.push_back(step_half_planes_[i][j]);
    }
    if (hs.empty()) {
      continue;
    }
    Position p = (*X_ref)[i].head<2>();
    ProjectOntoHalfPlanes(hs, kSweeps, &p);
    const double shift = (p - (*X_ref)[i].head<2>()).norm();
    if (shift < kMinShift) {
      continue;
    }
    (*X_ref)[i](0) = p(0);
    (*X_ref)[i](1) = p(1);
    if (first < 0) {
      first = i;
    }
    if (shift > max_shift) {
      max_shift = shift;
      worst = i;
    }
  }
  // 硬边界：每步内移量按横向计算，再向前后线性展开，使种子提前平缓靠拢
  constexpr int kHardShapeRampSteps = 20;
  std::vector<double> need(horizon_ + 1, 0.0);
  bool any_hard = false;
  for (int i = 1; i <= horizon_ && i < static_cast<int>(step_hard_planes_.size());
       ++i) {
    if (step_hard_planes_[i].empty()) {
      continue;
    }
    Position p = (*X_ref)[i].head<2>();
    ProjectOntoHalfPlanes(step_hard_planes_[i], kSweeps, &p);
    const Position n((-std::sin((*X_ref)[i](2))), std::cos((*X_ref)[i](2)));
    need[i] = n.dot(p - (*X_ref)[i].head<2>());
    any_hard = any_hard || std::fabs(need[i]) >= kMinShift;
  }
  if (any_hard) {
    for (int i = 1; i <= horizon_; ++i) {
      double left = 0.0;
      double right = 0.0;
      const int lo = std::max(1, i - kHardShapeRampSteps);
      const int hi = std::min(horizon_, i + kHardShapeRampSteps);
      for (int j = lo; j <= hi; ++j) {
        const double w =
            1.0 - static_cast<double>(std::abs(j - i)) / kHardShapeRampSteps;
        left = std::max(left, need[j] * w);
        right = std::min(right, need[j] * w);
      }
      const double shift = left + right;
      if (std::fabs(shift) < kMinShift) {
        continue;
      }
      const Position n((-std::sin((*X_ref)[i](2))), std::cos((*X_ref)[i](2)));
      (*X_ref)[i](0) += shift * n(0);
      (*X_ref)[i](1) += shift * n(1);
      if (first < 0 || i < first) {
        first = i;
      }
      if (std::fabs(shift) > max_shift) {
        max_shift = std::fabs(shift);
        worst = i;
      }
    }
  }
  if (first < 0) {
    return false;
  }
  // 航向按移动后的点重算，速度不变
  for (int i = std::max(1, first - 1); i <= horizon_; ++i) {
    const Position d = (*X_ref)[std::min(i + 1, horizon_)].head<2>() -
                       (*X_ref)[i - 1].head<2>();
    if (d.norm() > 1e-6) {
      (*X_ref)[i](2) = std::atan2(d(1), d(0));
    }
  }
  ADEBUG << "[MultiCandiOpt] reference shaped off squeezing obstacles and "
         << "hard road boundary from step " << first << ", max shift " << max_shift << "m at step "
         << worst;
  return true;
}

void ConstraintProjection::AppendObstacleHalfPlanes(
    const ConstraintObstacle& obs, const std::vector<State>& X_ref) {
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
    const ConvexCollisionPoly& full = obs.collision_polys[i];
    if (!full.valid) {
      continue;
    }
    const Position p_ref = X_ref[i].head<2>();
    const double sd_ref = SignedDistance(full, p_ref);
    if (sd_ref > kConflictRange) {
      continue;
    }
    // 基向量取自车参考航向而非参考线切向；与路沿所用参考线系在变道、弯道中差一个
    // 航向角，AppendRoadHalfPlanes 跨系比较时需留容差。
    const Position t_ego(std::cos(X_ref[i](2)), std::sin(X_ref[i](2)));
    const Position n_ego(-t_ego(1), t_ego(0));
    const ConvexCollisionPoly& geo =
        obs.geo_polys[i].valid ? obs.geo_polys[i] : full;
    if (treat.guard()) {
      guarded_steps += AppendGuardPlane(i, full, geo, p_ref, n_ego) ? 1 : 0;
      continue;
    }

    // 半平面与退让下界成对写入。沿法向外扩 r 等价于支撑值加 r，斜墙可达距离按横纵
    // 分量分配。
    const double lon_reach = 0.5 * kLonDecelLimit * i * dt_ * i * dt_;
    const auto append = [&](const Position& nrm, double support) {
      const double hard = std::abs(nrm.dot(n_ego)) * kRoadBoundsLimitBuffer +
                          std::abs(nrm.dot(t_ego)) * kRearClearBuffer;
      const double reach = std::abs(nrm.dot(n_ego)) * lat_reach[i] +
                           std::abs(nrm.dot(t_ego)) * lon_reach;
      const HalfPlane h = ReachableHalfPlane(nrm, support, p_ref, reach);
      step_half_planes_[i].push_back(h);
      // 下界不得超过原值：某些方向 geo + 硬间距会大于完整多边形。
      step_relaxed_b_[i].push_back(std::min(
          h.b,
          ReachableHalfPlane(nrm, SupportValue(geo, nrm) + hard, p_ref, reach)
              .b));
    };

    // 种子横向落在碰撞多边形范围内，即其横向挡住种子
    const double side = n_ego.dot(p_ref);
    const bool lat_overlap = side <= SupportValue(full, n_ego) &&
                             side >= -SupportValue(full, -n_ego);

    // 纵向墙：刹得住则停在碰撞多边形近端之前，刹不住则不再前进。只在其横向挡住
    // 种子的步建（any_side 除外）。退不到其后方的步照加横向墙，hold 的退得到也加。
    bool behind = false;
    if (treat.lon_wall_at(i)) {
      if (treat.lon.any_side || lat_overlap) {
        const double rear = -SupportValue(full, -t_ego) - treat.lon.extra_gap;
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

    const double support = SupportValue(full, n);

    append(n, support);
    if (treat.lat.hold) {
      // 不比当前更近：可达量从种子算，种子靠近时近端墙会退让，这里按当前净距兜底
      HalfPlane& h = step_half_planes_[i].back();
      h.b = std::max(h.b,
                     std::min(support, SupportValue(geo, n) + hold_clear));
      // 并排挤压车：墙按其当前横速外推，上限为避让上限和路沿多留层
      if (treat.lat.push_speed > 0.0 && step_bounds_ok_[i]) {
        const LateralBounds& b = step_bounds_[i];
        const double cap_l =
            treat.side > 0
                ? std::min({b.motion_max, b.avoid_max,
                            b.road_max - b.road_extra})
                : std::max({b.motion_min, b.avoid_min,
                            b.road_min + b.road_extra});
        const double pushed =
            support +
            treat.lat.push_speed * std::min(i * dt_, kSqueezeCloseTime);
        h.b = std::max(h.b, std::min({pushed, n.dot(p_ref) + lat_reach[i],
                                      n.dot(b.proj_point +
                                            b.proj_normal * cap_l)}));
      }
      // 至多保持自车当前横向位置，不被并道预测和补余量推向另一侧；并排的步净距不足
      // kClosingMinClear 时才让到该净距。
      if (treat.lat.stay && step_bounds_ok_[i]) {
        const LateralBounds& b = step_bounds_[i];
        const double stay = n.dot(b.proj_point + b.proj_normal * ego_l_);
        const double cap =
            behind ? stay
                   : std::max(stay, SupportValue(geo, n) + kClosingMinClear);
        h.b = std::min(h.b, cap);
        step_relaxed_b_[i].back() = std::min(step_relaxed_b_[i].back(), h.b);
      }
      step_squeeze_planes_[i].push_back(
          static_cast<int>(step_half_planes_[i].size()) - 1);
      if (treat.lon_wall_at(i) || treat.lat.no_edge_extra) {
        step_squeeze_yield_[i] = 1;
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

bool ConstraintProjection::AppendGuardPlane(const int step,
                                            const ConvexCollisionPoly& full,
                                            const ConvexCollisionPoly& geo,
                                            const Position& p_ref,
                                            const Position& n_ego) {
  // 种子完全在其一侧且余量足够时才建；纵向错开的步不管
  for (const double side : {1.0, -1.0}) {
    const Position n = side * n_ego;
    const double b = SupportValue(full, n);
    if (n.dot(p_ref) < b) {
      continue;
    }
    step_half_planes_[step].push_back({n, b});
    step_relaxed_b_[step].push_back(
        std::min(b, SupportValue(geo, n) + kRoadBoundsLimitBuffer));
    return true;
  }
  return false;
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
    // 逐级退让，可行即止，不一次退到底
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
  for (int i = 1; i <= horizon_; ++i) {
    if (!step_bounds_ok_[i]) {
      // 该步取不到可信边界（如掉头时参考线与车道近乎正交），视为无信息跳过，
      // 不拒绝候选。
      step_road_[i].valid = true;
      ++bound_missing_steps_;
      continue;
    }
    const LateralBounds bounds = RecoveredBounds(i);

    // 种子出界说明领航车已经开出了这条车道/这条路（路口、地图缺失、地图过时），
    // 边界在这儿不再成立。从这一步起停用它，而不是撑开边界去容纳种子——后者会
    // 让任何一个坏种子把硬边界一路拖出去。停用是一次性的，中途不再接回来。
    StepRoadBound& rb = step_road_[i];
    rb.valid = true;
    const Position& o = bounds.proj_point;
    const Position& n = bounds.proj_normal;
    rb.n = n;
    rb.proj_point = o;
    if (lane_dropped_step_ < 0 &&
        (bounds.ref_l < bounds.motion_min - kRoadBoundsLimitBuffer ||
         bounds.ref_l > bounds.motion_max + kRoadBoundsLimitBuffer)) {
      lane_dropped_step_ = i;
    }
    if (road_dropped_step_ < 0 &&
        (bounds.ref_l < bounds.road_min - kRoadBoundsLimitBuffer ||
         bounds.ref_l > bounds.road_max + kRoadBoundsLimitBuffer)) {
      road_dropped_step_ = i;
    }
    if (road_dropped_step_ >= 0) {
      continue;
    }
    // 只出了车道线：退回路沿，路沿本身还有效。
    const bool keep_lane = lane_dropped_step_ < 0;
    double min_l = keep_lane ? bounds.motion_min : bounds.road_min;
    double max_l = keep_lane ? bounds.motion_max : bounds.road_max;

    // 在 X_ref[i] 的投影点处线性化路沿，与障碍物墙一起求交集

    // 车道线是偏好、障碍物间距是安全约束，冲突时车道线退让到墙要求的位置；墙与路沿
    // 法向不重合，换算需用墙自身的法向。
    for (const auto& h : step_half_planes_[i]) {
      const double along = h.n.dot(n);
      if (std::abs(along) < kLaneYieldNormalDot) {
        continue;
      }
      // h.n·x >= h.b 在过 o 的横向轴上：along 为正是 l 的下界，为负是上界。
      const double lat = (h.b - h.n.dot(o)) / along;
      if (along > 0.0) {
        max_l = std::max(max_l, lat);
      } else {
        min_l = std::min(min_l, lat);
      }
    }
    // 退让至多到避让上限（与判绕行侧同源）；无地图车道时上限为虚拟车道，随领航车
    // 变道移动，不据此限制退让。
    if (bounds.road_from_map) {
      min_l = std::max(min_l, bounds.avoid_min);
      max_l = std::min(max_l, bounds.avoid_max);
    }
    // 区间为空时折到中点，保证该步有解（路沿退让下界等于原值，无法再退让）
    if (max_l < min_l) {
      min_l = max_l = 0.5 * (max_l + min_l);
    }
    // 路沿层单独折一次。只有地图边界折叠才算路窄放不下车身；虚拟线照常建半平面，
    // 但不参与出口拒绝。
    double road_lo_l = bounds.road_min;
    double road_hi_l = bounds.road_max;
    if (road_hi_l < road_lo_l) {
      road_lo_l = road_hi_l = 0.5 * (road_lo_l + road_hi_l);
      if (bounds.road_from_map) {
        ++road_too_narrow_steps_;
      }
    }
    // 地图路沿多留层是舒适余量：只收窄走廊，不用于判绕行侧和出口验收，与障碍物冲突
    // 时随其舒适余量退让。退向挤压车后方、守位超慢车的并排步不多留。
    double soft_min = min_l;
    double soft_max = max_l;
    if (!step_squeeze_yield_[i]) {
      double extra_lo = 0.0;
      double extra_hi = 0.0;
      ExtraEdges(i, bounds, &extra_lo, &extra_hi);
      soft_min = std::min(max_l, std::max(min_l, extra_lo));
      soft_max = std::max(soft_min, std::min(max_l, extra_hi));
    }
    // 路沿只放宽起点恢复余量，不按未来种子做可达性裁剪
    const HalfPlane lower{n, n.dot(o) + soft_min};
    const HalfPlane upper{-n, -n.dot(o) - soft_max};
    step_half_planes_[i].push_back(lower);
    step_half_planes_[i].push_back(upper);
    step_relaxed_b_[i].push_back(n.dot(o) + min_l);
    step_relaxed_b_[i].push_back(-n.dot(o) - max_l);

    rb.has_bound = true;
    rb.lo = lower.b;
    rb.hi = -upper.b;
    rb.road_lo = n.dot(o) + road_lo_l;
    rb.road_hi = n.dot(o) + road_hi_l;
    rb.avoid_lo = n.dot(o) + bounds.avoid_min;
    rb.avoid_hi = n.dot(o) + bounds.avoid_max;
    rb.road_hard = bounds.road_from_map;
    rb.seed_proj = n.dot(X_ref[i].head<2>());
    rb.theta_road = std::atan2(-n.x(), n.y());
    TractorLateralReach(truck_config_, X_ref[i](2) - rb.theta_road,
                        &rb.reach_left, &rb.reach_right);
  }
}

Position ConstraintProjection::RoadRecovery(const int step) const {
  return initial_road_violation_ * RecoveryDecay(step);
}

ConstraintProjection::LateralBounds ConstraintProjection::RecoveredBounds(
    const int step) const {
  LateralBounds b = step_bounds_[step];
  const Position recovery = RoadRecovery(step);
  b.road_min -= recovery(0);
  b.road_max += recovery(1);
  b.motion_min -= recovery(0);
  b.motion_max += recovery(1);
  b.avoid_min -= recovery(0);
  b.avoid_max += recovery(1);
  return b;
}

void ConstraintProjection::HardLateralRange(const int step,
                                            const Position& p_ref,
                                            const LateralBounds& b,
                                            double* const lo,
                                            double* const hi) const {
  // 参考点沿参考线法向平移 d：n·(p + d·n_ref) >= b，每条半平面给出 d 的上界或
  // 下界（四角按该步航向固定）。
  double d_lo = -std::numeric_limits<double>::infinity();
  double d_hi = std::numeric_limits<double>::infinity();
  if (step >= 0 && step < static_cast<int>(step_hard_planes_.size())) {
    for (const auto& h : step_hard_planes_[step]) {
      const double dot = h.n.dot(b.proj_normal);
      if (std::abs(dot) < kHardLateralDot) {
        continue;
      }
      const double d = (h.b - h.n.dot(p_ref)) / dot;
      if (dot > 0.0) {
        d_lo = std::max(d_lo, d);
      } else {
        d_hi = std::min(d_hi, d);
      }
    }
  }
  // 不比种子更紧：种子压着硬边界时该侧只限制继续外移
  *lo = b.ref_l + std::min(0.0, d_lo);
  *hi = b.ref_l + std::max(0.0, d_hi);
}

void ConstraintProjection::ExtraEdges(const int step, const LateralBounds& b,
                                      double* const lo,
                                      double* const hi) const {
  // 起点在多留层内时只放宽该层，硬路沿不放宽
  const Position extra_rec = initial_extra_violation_ * RecoveryDecay(step);
  *lo = b.road_min + b.road_extra - extra_rec(0);
  *hi = b.road_max - b.road_extra + extra_rec(1);
}

double ConstraintProjection::RecoveryDecay(const int step) const {
  const double t =
      step >= 0 && step < static_cast<int>(recovery_s_.size())
          ? pnc::Clamp(recovery_s_[step] / recovery_dist_, 0.0, 1.0)
          : pnc::Clamp(step * dt_ / kRoadReturnTime, 0.0, 1.0);
  // smoothstep 的首尾斜率为零，避免起点立即要求非零的横向回收速度。
  return 1.0 - t * t * (3.0 - 2.0 * t);
}

ConstraintProjection::RoadCheck ConstraintProjection::CheckRoadViolation(
    const std::vector<State>& X, const bool exact_hard) const {
  RoadCheck out;
  const double invalid = std::numeric_limits<double>::infinity();
  if (static_cast<int>(X.size()) != horizon_ + 1 ||
      static_cast<int>(step_road_.size()) != horizon_ + 1) {
    out.road = out.excess = out.lane = out.heading_extra = invalid;
    out.rejected = out.lane_exceeded = true;
    return out;
  }
  for (int i = 1; i <= horizon_; ++i) {
    const StepRoadBound& rb = step_road_[i];
    if (!rb.valid || !X[i].allFinite()) {
      out.road = out.excess = out.lane = out.heading_extra = invalid;
      out.rejected = out.lane_exceeded = true;
      return out;
    }
    // 硬边界不扣种子越界：种子越过路沿时输出也不得越过。远端只约束不拒
    double hard_viol = 0.0;
    if (exact_hard) {
      std::vector<Position> offsets;
      TractorCornerOffsets(X[i](2), &offsets);
      for (const auto& side : hard_sides_) {
        if (!side.active(i)) {
          continue;
        }
        const double margin = hard_buffer_ - HardAllowance(side, i);
        for (const auto& o : offsets) {
          double dist = 0.0;
          Position n = Position::Zero();
          if (HardBoundaryDistance(side, X[i].head<2>() + o, &dist, &n)) {
            hard_viol = std::max(hard_viol, margin - dist);
          }
        }
      }
    } else if (i < static_cast<int>(step_hard_planes_.size())) {
      for (const auto& h : step_hard_planes_[i]) {
        hard_viol = std::max(hard_viol, h.b - h.n.dot(X[i].head<2>()));
      }
    }
    if (hard_viol > 0.0) {
      out.hard = std::max(out.hard, hard_viol);
      if (i * dt_ <= kHardRejectTime) {
        // 换算到 kRoadBoundsLimitBuffer 的口径：超过它就是车身越过了边界。
        const double reject_viol =
            hard_viol - (hard_buffer_ - kRoadBoundsLimitBuffer);
        out.road = std::max(out.road, reject_viol);
        out.excess = std::max(out.excess, reject_viol);
      }
    }
    if (!rb.has_bound) {
      continue;
    }
    const double proj = rb.n.dot(X[i].head<2>());
    out.lane = std::max(out.lane, std::max(rb.lo - proj, proj - rb.hi));
    out.avoid = std::max(out.avoid,
                         std::max(rb.avoid_lo - proj, proj - rb.avoid_hi));
    // 只有地图路沿才是硬边界；无地图时为编队虚拟线，越界量归入 lane，只报不拒
    if (!rb.road_hard) {
      continue;
    }
    const double under = rb.road_lo - proj;
    const double over = proj - rb.road_hi;
    const double viol = std::max(under, over);
    // 种子越界到硬间距以内是允许的（超出则该步边界已停用），只计输出比种子多越出
    // 的部分。
    const double seed_viol = std::max(
        0.0, std::max(rb.road_lo - rb.seed_proj, rb.seed_proj - rb.road_hi));
    out.excess = std::max(out.excess, viol - seed_viol);
    if (viol > out.road) {
      out.road = viol;
      out.worst_step = i;
      out.worst_width = rb.road_hi - rb.road_lo;
      out.worst_seed = seed_viol;
      out.worst_psi = pnc::NormalizeAngle(X[i](2) - rb.theta_road);
    }

    double left = 0.0;
    double right = 0.0;
    TractorLateralReach(truck_config_, X[i](2) - rb.theta_road, &left, &right);
    out.heading_extra = std::max(
        out.heading_extra,
        std::max(under + right - rb.reach_right, over + left - rb.reach_left));
  }
  out.rejected = out.excess > kRoadBoundsLimitBuffer;
  out.lane_exceeded = out.lane > kRoadBoundsLimitBuffer;
  return out;
}

void ConstraintProjection::BuildCollisionPolygons(
    const std::vector<State>& X_ref) {
  // 车辆类总要建（纵向车距按它量），其余类有对应障碍物才建
  footprints_ = FootprintSet();
  EnsureFootprint(kVehicle, X_ref, &footprints_);

  // 复用判据需比较后向伸出，预先计算
  std::vector<double> rear_reach(X_ref.size());
  for (size_t i = 0; i < X_ref.size(); ++i) {
    rear_reach[i] = RearReach(truck_config_, X_ref[i](3));
  }

  std::vector<PolyPoint> body;  // 逐步复用，避免每步一次堆分配
  for (auto& obs : obstacles_) {
    obs.collision_polys.resize(horizon_ + 1);
    obs.geo_polys.resize(horizon_ + 1);
    for (int i = 0; i <= horizon_; ++i) {
      obs.collision_polys[i].Reset();
      obs.geo_polys[i].Reset();
    }
    if (obs.obstacle_ptr == nullptr || obs.body_local.size() < 3) {
      continue;
    }
    const MarginClass c = ClassOf(obs);
    EnsureFootprint(c, X_ref, &footprints_);
    const EgoFootprints& fp = footprints_.fp[c];

    // 逐步剪枝半径，与 ObstacleSelector::IsRelevant 同源；超出半径的步建墙和穿透
    // 判定都用不到。
    const double prune_r = footprints_.reach[c] + obs.circumradius +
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
        obs.collision_polys[i] = obs.collision_polys[cached];
        obs.geo_polys[i] = obs.geo_polys[cached];
        continue;
      }
      BuildPolyAt(&obs, i, fp, &body);
      cached = i;
    }
  }
}

void ConstraintProjection::BuildPolyAt(ConstraintObstacle* const obs,
                                       const int i, const EgoFootprints& fp,
                                       std::vector<PolyPoint>* const body) {
  PlaceOutlineInto(obs->body_local, obs->prediction[i](0),
                   obs->prediction[i](1), obs->prediction[i](2), body);
  // body_local 已规范化，刚体变换只会挪动最低点。
  RotateToBottomStart(body);
  MinkowskiSumConvexInto(*body, fp.full[i], &obs->collision_polys[i]);
  MinkowskiSumConvexInto(*body, fp.geo[i], &obs->geo_polys[i]);
}

void ConstraintProjection::UseRawPrediction(ConstraintObstacle* const obs) {
  const EgoFootprints& fp = footprints_.fp[ClassOf(*obs)];
  if (static_cast<int>(fp.full.size()) != horizon_ + 1 ||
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
    obs->collision_polys[i].Reset();
    obs->geo_polys[i].Reset();
    if (i <= last) {
      BuildPolyAt(obs, i, fp, &body);
    }
  }
}

void ConstraintProjection::MarkSqueezing(Frame* const frame,
                                         const std::vector<State>& X_ref) {
  // 无车道线时不判挤压
  if (frame == nullptr || frame->ego_lane_id().empty()) {
    return;
  }
  const Position p0 = X_ref[0].head<2>();
  const Position t0(std::cos(X_ref[0](2)), std::sin(X_ref[0](2)));
  const double along = t0.dot(p0);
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
    ADEBUG << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id()
           << " squeezes ego, clear=" << clear << "m, use raw prediction";
  }
}

bool ConstraintProjection::IsStaticSmall(const ConstraintObstacle& obs) {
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

ConstraintProjection::MarginClass ConstraintProjection::ClassOf(
    const ConstraintObstacle& obs, const bool with_small) {
  if (obs.obstacle_ptr != nullptr && obs.obstacle_ptr->is_occ()) {
    return kOcc;
  }
  if (with_small && IsStaticSmall(obs)) {
    return kSmall;
  }
  if (obs.vulnerable()) {
    return kVulnerable;
  }
  return obs.large() ? kLarge : kVehicle;
}

void ConstraintProjection::EnsureFootprint(const MarginClass c,
                                           const std::vector<State>& X,
                                           FootprintSet* const set) const {
  if (!set->fp[c].full.empty()) {
    return;
  }
  const auto& cc = config_.constraint_config();
  const double v = X[0](3);
  double lon = SpeedDependentLonMargin(cc, v);
  double lat = SpeedDependentLatMargin(cc, v);
  switch (c) {
    case kOcc:
      // OCC 静止且轮廓来自感知多边形，不需要跟车距离
      lon = kLonSafetyMarginOcc;
      lat = kLatSafetyMarginOcc;
      break;
    case kSmall:
      lat = std::max(0.0, lat - kSmallLatMarginCut);
      break;
    case kVulnerable:
      lat = SpeedDependentLatMargin(cc, v, true);
      break;
    case kLarge:
      lat = SpeedDependentLatMargin(cc, v, false, true);
      break;
    default:
      break;
  }
  set->fp[c] = MakeEgoFootprints(truck_config_, X, lon, lat);
  set->reach[c] = EgoCollisionReach(truck_config_, lon, lat);
}

bool ConstraintProjection::IsHardRoadBoundary(
    const pnc::RoadBoundaryPointType type) {
  return type == pnc::ROAD_BOUNDARY_TYPE_CURB ||
         type == pnc::ROAD_BOUNDARY_TYPE_BARRIER ||
         type == pnc::ROAD_BOUNDARY_TYPE_NATURAL ||
         type == pnc::ROAD_BOUNDARY_TYPE_DITCH;
}

void ConstraintProjection::TractorCornerOffsets(
    const double theta, std::vector<Position>* const offsets) const {
  const auto& tractor = truck_config_.tractor_config();
  const double center_offset = tractor.rear_axle_to_center();
  const std::vector<PolyPoint> corners = BuildBoxCorners(
      center_offset * std::cos(theta), center_offset * std::sin(theta), theta,
      0.5 * tractor.length(), 0.5 * tractor.width());
  offsets->assign(corners.begin(), corners.end());
}

void ConstraintProjection::PrepareHardBoundary(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::vector<State>& X_ref) {
  hard_sides_.clear();
  if (reference_line_info == nullptr ||
      static_cast<int>(X_ref.size()) != horizon_ + 1) {
    return;
  }
  const auto& geometry =
      reference_line_info->reference_line().road_boundary_geometry();
  if (geometry == nullptr) {
    return;
  }
  // 只保留种子包围盒附近的一段，排除环形匝道绕回的远处
  double min_x = std::numeric_limits<double>::infinity();
  double min_y = min_x;
  double max_x = -min_x;
  double max_y = -min_x;
  for (const auto& x : X_ref) {
    min_x = std::min(min_x, x(0));
    max_x = std::max(max_x, x(0));
    min_y = std::min(min_y, x(1));
    max_y = std::max(max_y, x(1));
  }
  min_x -= kHardSearchMargin;
  min_y -= kHardSearchMargin;
  max_x += kHardSearchMargin;
  max_y += kHardSearchMargin;
  const auto inside = [&](const pnc::Vec2d& p) {
    return p.x() >= min_x && p.x() <= max_x && p.y() >= min_y &&
           p.y() <= max_y;
  };
  const Position start = X_ref[0].head<2>();
  std::vector<Position> offsets;
  TractorCornerOffsets(X_ref[0](2), &offsets);

  const auto add_side = [&](const std::vector<pnc::Vec2d>& points,
                            const std::vector<pnc::RoadBoundaryPointType>& types,
                            const bool left) {
    if (points.size() < 2 || types.size() != points.size()) {
      return;
    }
    // 取包围盒内首点到末点，前后各多带一个点以保留线段
    int first = -1;
    int last = -1;
    bool has_hard = false;
    for (int j = 0; j < static_cast<int>(points.size()); ++j) {
      if (inside(points[j])) {
        first = first < 0 ? j : first;
        last = j;
        has_hard = has_hard || IsHardRoadBoundary(types[j]);
      }
    }
    if (first < 0 || !has_hard) {
      return;
    }
    first = std::max(first - 1, 0);
    last = std::min(last + 1, static_cast<int>(points.size()) - 1);
    if (last - first < 1) {
      return;
    }
    HardBoundarySide side;
    for (int j = first; j <= last; ++j) {
      side.points.emplace_back(points[j].x(), points[j].y());
      side.types.push_back(types[j]);
    }
    // EM 边界点按道路方向排列：左边界道路在右侧，右边界道路在左侧；不按车头判断，
    // 掉头时车头已转向。
    side.road_on_right = left;
    // 规划起点（后轴）已在该边界外时本帧不用这一侧，不往回拉：掉头出豁口后 EM 仍
    // 给原路（L4-40979）。不分类型；仅车角压线时照常收回。用整条折线判：裁剪后
    // 起点最近点可能落在裁剪端点上，按端点距离会把出界判成路内（L4-43891）。
    HardBoundarySide whole;
    whole.road_on_right = left;
    for (size_t j = 0; j < points.size(); ++j) {
      whole.points.emplace_back(points[j].x(), points[j].y());
    }
    whole.types = types;
    double start_dist = 0.0;
    Position start_n = Position::Zero();
    pnc::RoadBoundaryPointType start_type = pnc::ROAD_BOUNDARY_TYPE_NONE;
    if (BoundaryDistance(whole, start, &start_dist, &start_n, &start_type) &&
        start_dist < 0.0) {
      ADEBUG << "[MultiCandiOpt] start is " << -start_dist << "m outside the "
             << (left ? "left" : "right") << " road boundary (type "
             << start_type << "), ignore it";
      return;
    }
    for (const auto& o : offsets) {
      double dist = 0.0;
      Position n = Position::Zero();
      if (HardBoundaryDistance(side, start + o, &dist, &n)) {
        side.initial_violation =
            std::max(side.initial_violation, hard_buffer_ - dist);
      }
    }
    // 种子从豁口出去后 EM 仍给原路，远端最近线段会切到旁边的路沿，算出越界十几米
    // 把种子往回拉（L4-43993）。从穿出那步起不再用这一侧。
    side.exit_step = SeedExitStep(side, X_ref);
    if (side.exit_step > 0) {
      ADEBUG << "[MultiCandiOpt] seed leaves the "
             << (left ? "left" : "right")
             << " road boundary through an opening at step " << side.exit_step;
    }
    hard_sides_.push_back(std::move(side));
  };
  add_side(geometry->left, geometry->left_types, true);
  add_side(geometry->right, geometry->right_types, false);
}

int ConstraintProjection::SeedExitStep(const HardBoundarySide& side,
                                       const std::vector<State>& X_ref) {
  const auto cross = [](const Position& a, const Position& b) {
    return a(0) * b(1) - a(1) * b(0);
  };
  const auto& pts = side.points;
  for (size_t i = 1; i < X_ref.size(); ++i) {
    const Position p = X_ref[i - 1].head<2>();
    const Position r = X_ref[i].head<2>() - p;
    for (size_t j = 0; j + 1 < pts.size(); ++j) {
      const Position s = pts[j + 1] - pts[j];
      const double den = cross(r, s);
      if (std::abs(den) < 1e-9) {
        continue;
      }
      const Position q = pts[j] - p;
      const double t = cross(q, s) / den;
      const double u = cross(q, r) / den;
      if (t < 0.0 || t > 1.0 || u < 0.0 || u > 1.0) {
        continue;
      }
      // 起点在路内，首次相交即往外穿；与 BoundaryDistance 一样两端都硬才算路沿
      const bool hard = IsHardRoadBoundary(side.types[j]) &&
                        IsHardRoadBoundary(side.types[j + 1]);
      return hard ? -1 : static_cast<int>(i);
    }
  }
  return -1;
}

bool ConstraintProjection::HardBoundaryDistance(const HardBoundarySide& side,
                                                const Position& c,
                                                double* const dist,
                                                Position* const n) {
  pnc::RoadBoundaryPointType type = pnc::ROAD_BOUNDARY_TYPE_NONE;
  return BoundaryDistance(side, c, dist, n, &type) && IsHardRoadBoundary(type);
}

bool ConstraintProjection::BoundaryDistance(
    const HardBoundarySide& side, const Position& c, double* const dist,
    Position* const n, pnc::RoadBoundaryPointType* const type) {
  const auto& pts = side.points;
  double best = std::numeric_limits<double>::infinity();
  size_t seg = 0;
  double best_u = 0.0;
  for (size_t j = 0; j + 1 < pts.size(); ++j) {
    const Position d = pts[j + 1] - pts[j];
    const double l2 = d.squaredNorm();
    if (l2 < 1e-9) {
      continue;
    }
    const double u = pnc::Clamp((c - pts[j]).dot(d) / l2, 0.0, 1.0);
    const double dd = (pts[j] + u * d - c).squaredNorm();
    if (dd < best) {
      best = dd;
      seg = j;
      best_u = u;
    }
  }
  if (!std::isfinite(best)) {
    return false;
  }
  // 两端均为硬类型的线段才算硬，否则按非硬端计；路沿不向路口开口内延伸半段
  // （L4-41306）。
  const pnc::RoadBoundaryPointType near_type =
      side.types[best_u < 0.5 ? seg : seg + 1];
  const pnc::RoadBoundaryPointType far_type =
      side.types[best_u < 0.5 ? seg + 1 : seg];
  *type = IsHardRoadBoundary(far_type) ? near_type : far_type;
  const auto road_normal = [&](const size_t j) {
    const Position d = pts[j + 1] - pts[j];
    const double len = d.norm();
    if (len < 1e-6) {
      return Position(Position::Zero());
    }
    return side.road_on_right ? Position(d.y() / len, -d.x() / len)
                              : Position(-d.y() / len, d.x() / len);
  };
  const Position q = pts[seg] + best_u * (pts[seg + 1] - pts[seg]);
  Position m = road_normal(seg);
  // 最近点在拐点上时按两侧法向的平分线判内外，路内按到拐点的距离算，避免凸拐点
  // 处把延长线当作边界。
  constexpr double kVertexU = 1e-6;
  if (best_u <= kVertexU || best_u >= 1.0 - kVertexU) {
    const bool at_start = best_u <= kVertexU;
    const Position v = c - q;
    if (!(at_start ? seg > 0 : seg + 2 < pts.size())) {
      // 折线端点外无边界，只按到端点的距离算，不用延长线判出界
      if (v.norm() < 1e-6) {
        return false;
      }
      m = v.normalized();
    } else {
      const Position mid = m + road_normal(at_start ? seg - 1 : seg + 1);
      if (mid.norm() > 1e-6) {
        m = mid.normalized();
      }
      if (v.norm() > 1e-6 && v.dot(m) > 0.0) {
        m = v.normalized();
      }
    }
  }
  if (m.norm() < 1e-6) {
    return false;
  }
  *n = m;
  *dist = m.dot(c - q);
  return true;
}

void ConstraintProjection::UpdateHardBoundaryPlanes(
    const std::vector<State>& X) {
  step_hard_planes_.assign(horizon_ + 1, {});
  if (hard_sides_.empty() || static_cast<int>(X.size()) != horizon_ + 1) {
    return;
  }
  std::vector<Position> offsets;
  for (int i = 1; i <= horizon_; ++i) {
    if (!X[i].allFinite()) {
      continue;
    }
    const Position p = X[i].head<2>();
    TractorCornerOffsets(X[i](2), &offsets);
    for (const auto& side : hard_sides_) {
      if (!side.active(i)) {
        continue;
      }
      const double margin = hard_buffer_ - HardAllowance(side, i);
      for (const auto& o : offsets) {
        double dist = 0.0;
        Position n = Position::Zero();
        if (!HardBoundaryDistance(side, p + o, &dist, &n) ||
            dist > kHardPlaneRange) {
          continue;
        }
        // 角点 n·(p+o) 要离边界 margin；o 按这一步航向固定，对后轴是线性的。
        step_hard_planes_[i].push_back(HalfPlane{n, n.dot(p) + margin - dist});
      }
    }
  }
}

bool ConstraintProjection::IsStationary(const ConstraintObstacle& obs) {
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

bool ConstraintProjection::IsNewTrack(const ConstraintObstacle& obs) const {
  if (track_ages_ == nullptr || obs.obstacle_ptr == nullptr ||
      obs.obstacle_ptr->is_occ() || IsStationary(obs)) {
    return false;
  }
  const auto it = track_ages_->find(obs.obstacle_ptr->id());
  return it != track_ages_->end() && it->second < kNewTrackFrames;
}

double ConstraintProjection::MaxPenetration(const std::vector<State>& X) {
  double max_depth = 0.0;
  if (static_cast<int>(X.size()) != horizon_ + 1) {
    return max_depth;
  }
  std::vector<PolyPoint> body;
  for (auto& obs : obstacles_) {
    if (static_cast<int>(obs.collision_polys.size()) != horizon_ + 1 ||
        static_cast<int>(obs.geo_polys.size()) != horizon_ + 1) {
      continue;
    }
    const MarginClass c = ClassOf(obs);
    const EgoFootprints& fp = footprints_.fp[c];
    // 碰撞多边形在以障碍物原点为心、两者外接半径之和为半径的圆内，圆外无穿透；
    // 补建判据比剪枝半径紧（不含 √2 和漂移余量）。
    const double reach = footprints_.reach[c] + obs.circumradius;
    const double reach_sq = reach * reach;
    // 从 i=1 起，i=0 为固定初始状态
    const int last = std::min(horizon_, obs.last_step);
    for (int i = 1; i <= last; ++i) {
      if (!obs.collision_polys[i].valid) {
        // 该步已被剪枝：剪枝按 X_ref，这里查的是 X_，偏差较大时仍可能触及，需补建
        if (static_cast<int>(fp.full.size()) != horizon_ + 1 ||
            obs.body_local.size() < 3 ||
            (obs.prediction[i].head<2>() - X[i].head<2>()).squaredNorm() >
                reach_sq) {
          continue;
        }
        BuildPolyAt(&obs, i, fp, &body);
        if (!obs.collision_polys[i].valid) {
          continue;
        }
      }
      const double d = SignedDistance(obs.collision_polys[i], X[i].head<2>());
      if (d < 0.0) {
        max_depth = std::max(max_depth, -d);
      }
    }
  }
  return max_depth;
}

ConstraintProjection::PenetrationCheck
ConstraintProjection::CheckOutputPenetration(
    const std::vector<State>& X) const {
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
  FootprintSet set;
  EnsureFootprint(kVehicle, X, &set);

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
    const MarginClass c = ClassOf(obs, false);
    EnsureFootprint(c, X, &set);
    const EgoFootprints& fp = set.fp[c];
    const bool is_stop =
        obs.obstacle_ptr != nullptr &&
        std::find(stop_ids_.begin(), stop_ids_.end(),
                  obs.obstacle_ptr->id()) != stop_ids_.end();
    // 外接圆外无穿透，与 MaxPenetration 的补建判据同源
    const double reach = set.reach[c] + obs.circumradius;
    const double reach_sq = reach * reach;
    const int last = std::min(horizon_, obs.last_step);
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
      MinkowskiSumConvexInto(body, fp.full[i], &poly);
      if (!poly.valid) {
        continue;
      }
      const double d_full = SignedDistance(poly, X[i].head<2>());
      // 含余量的多边形未穿透时车身也不会，省去 geo 归并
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
      MinkowskiSumConvexInto(body, fp.geo[i], &poly);
      if (!poly.valid) {
        continue;
      }
      const double d_body = SignedDistance(poly, X[i].head<2>());
      if (d_body < 0.0) {
        body_max = std::max(body_max, -d_body);
      }
    }
  }
  out.full = full_max;
  out.body = body_max;
  out.stop_full = stop_max;
  out.rejected = body_max > kMaxBodyOverlap;
  return out;
}

std::vector<ConstraintProjection::StepBoundInfo>
ConstraintProjection::GetStepBounds() const {
  std::vector<StepBoundInfo> result;
  result.reserve(step_road_.size());
  for (const auto& sr : step_road_) {
    StepBoundInfo info;
    info.n = sr.n;
    info.proj_point = sr.proj_point;
    info.lo = sr.lo;
    info.hi = sr.hi;
    info.road_lo = sr.road_lo;
    info.road_hi = sr.road_hi;
    info.has_bound = sr.has_bound;
    info.road_hard = sr.road_hard;
    result.push_back(info);
  }
  return result;
}

std::vector<ConstraintProjection::ObstacleBoundInfo>
ConstraintProjection::GetObstacleBounds() const {
  std::vector<ObstacleBoundInfo> result;
  result.reserve(obstacles_.size());
  for (const auto& obs : obstacles_) {
    if (obs.obstacle_ptr == nullptr) continue;
    ObstacleBoundInfo info;
    info.obstacle_id = obs.obstacle_ptr->id();
    // Use collision_polys (Minkowski sum) for constraint visualization
    info.polygons_per_step.reserve(obs.collision_polys.size());
    for (const auto& poly : obs.collision_polys) {
      if (poly.valid && !poly.vertices.empty()) {
        info.polygons_per_step.push_back(poly.vertices);
      } else {
        info.polygons_per_step.push_back({});
      }
    }
    result.push_back(info);
  }
  return result;
}

}  // namespace planning
}  // namespace deepway
