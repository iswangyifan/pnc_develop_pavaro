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
// 无空间让行从起点就按这个减速度往它后面退。
constexpr double kNoRoomRetreatDecel = 1.5;  // m/s^2
// 要切进来的挤压车，车身净距低于它才横向让。
constexpr double kClosingMinClear = 0.6;  // m
// 挤压车按现在的横速这么久还贴不上，只是慢慢偏，不算要切进来（L4-39426）。
constexpr double kClosingContactTime = 5.0;  // s
// 要切进来的挤压车，贴上那一步自车至少留这么长的跟车时距（L4-39551）。
constexpr double kClosingHeadway = 0.5;  // s
// 一直并排挤的车，按现在的横速最多往前推这么久（L4-42350）。
constexpr double kSqueezeCloseTime = 3.0;  // s
// 车尾领先、比自车快的车，前这么久都没被追上就不躲也不刹。
constexpr double kAheadCheckTime = 3.0;  // s
// 并排或从后面上来的车比自车快这么多、这么久内能到车头前面，余量让不开时
// 让它先走，不为退到它后面刹车（L4-38702、L4-39846）。
constexpr double kFasterPassMinDv = 1.0;  // m/s
constexpr double kFasterPassTime = 5.0;   // s
// 种子朝它那边横移超过这么多，就算往它那边靠，照常让。
constexpr double kSeedTowardTol = 0.2;  // m

// 转角速率上限由它换算：横向 jerk ≈ v²·δ̇/L。
constexpr double kLatJerkLimit = 1.0;  // m/s^3
// 往 0 回正时横向力在减小，放宽到这个 jerk，再按实车回正速度（方向盘约
// 500°/s）封顶。否则出弯后车速一高就回不正，只能靠减速贴种子。
constexpr double kUnwindLatJerkLimit = 3.0;     // m/s^3
constexpr double kUnwindSteerWheelRate = 500.0;  // deg/s

// 车身到边界的最小硬间距
constexpr double kRoadBoundsLimitBuffer = 0.3;  // m

// 硬边界只在这个时间内越界才拒候选；更远的步只约束，靠下一帧重规划收回。
constexpr double kHardRejectTime = 3.0;  // s
// 车身到硬边界留的间距，按起点车速取：kHardBufferLowSpeed 以下取 Low，
// kHardBufferHighSpeed 以上取 kHardBoundaryBuffer，中间线性。低速时锥桶和路沿
// 的夹道才挤得过去（L4-41503）。多出 kRoadBoundsLimitBuffer 的部分只约束，验收
// 仍是车身真越过边界才拒。
constexpr double kHardBoundaryBuffer = 0.5;     // m
constexpr double kHardBoundaryBufferLow = 0.3;  // m
constexpr double kHardBufferLowSpeed = 1.0;     // m/s
constexpr double kHardBufferHighSpeed = 7.0;    // m/s
// 角点离硬边界超过这么远就不建半平面。
constexpr double kHardPlaneRange = 5.0;  // m
// 只取种子包围盒外扩这么多以内的边界折线。
constexpr double kHardSearchMargin = 20.0;  // m

// 路宽够时离地图路沿再多留这么多（共 0.5 m），窄路按余量递减。
constexpr double kRoadEdgeExtra = 0.2;  // m
// 多留之后参考点至少还要有的横向活动范围。
constexpr double kMinRoadCorridor = 0.2;  // m

// 避让时车身外缘最多越出车道线（或虚拟车道边线）多远。
constexpr double kAvoidOverLine = 0.5;  // m

// 车身和障碍物允许的重叠量，压过就拒掉这个候选。
constexpr double kMaxBodyOverlap = 0.02;  // m

// 车速低于它算自车已停住，出口验收不再查碰撞。
constexpr double kStandstillSpeed = 0.1;  // m/s

// 判"参考轨迹和这个障碍物到底冲不冲突"的死区
constexpr double kConflictDeadBand = 0.05;  // m

// 余量冲突的去抖门槛：一两步的擦碰当预测噪声，不值得动方向盘。
constexpr int kMinConflictSteps = 5;

// 冲突晚于这个时间才出现、它眼下又不在自车路径上，就不为它动方向：远端预测
// 不可靠（弯道内侧的车按直线预测会横穿过来），真逼近了每帧会重判。
constexpr double kFarConflictTime = 2.5;  // s
// 冲突在这个时间到 kFarConflictTime 之间的，要它真在往参考线横移才算切入，
// 只是预测线弯进来的按远处处理。
constexpr double kCutInConfirmTime = 2.0;  // s

// 预测里车身切进参考线不到这么深，当预测噪声，不按切入减速。
constexpr double kCutInMinDepth = 0.2;  // m

// 横穿判定：速度下限；与参考线切向的夹角在 [min, 180° - min] 内。
constexpr double kCrossingMinSpeed = 0.5;         // m/s
constexpr double kCrossingMinAngle = M_PI / 6.0;  // rad

// 参考点离碰撞多边形多远之内才建墙。预筛半径由它反推，两者必须同源。
constexpr double kConflictRange = 3.0;  // m

// OCC 的安全余量。它静止且轮廓来自感知多边形，不需要跟车距离。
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

// 车道线给障碍物让位所需的法向贴合度。再斜的墙语义是"跟在后面"，该减速。
constexpr double kLaneYieldNormalDot = 0.9;

// 自车压线起步时，把参考点收回车道内所需的时间。
constexpr double kLaneReturnTime = 3.0;  // s

// 仅用于起点已有的道路越界；不能因未来种子越界重新增加恢复余量。按种子走过
// 的路程收回，路程取起点车速走 kRoadReturnTime 和 kRoadReturnDist 中大的：
// 起步时几秒只走几米，车身横向挪不回来（L4-41502）。
constexpr double kRoadReturnTime = 2.0;   // s
constexpr double kRoadReturnDist = 15.0;  // m

// 牵引车轮廓相对后轴点、沿道路法向的最大伸出。psi 是车身与道路的夹角：车身
// 一斜，车头（或车尾）就替代半车宽成为最外侧的点。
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

void ConstraintProjection::Init(
    const std::shared_ptr<PlanningInternal>& internal,
    const MultiCandiTrajOptimizerConfig& config) {
  truck_config_ = pnc::TruckConfigProvider::GetConfig();
  config_ = config;
  selector_.Init(internal, config);
  horizon_ = config_.horizon();
  dt_ = config_.time_step();
  
  double acc_min = FLAGS_longitudinal_acceleration_lower_bound - 0.5;
  // 只取查表值：控制把轨迹最大加速度写回 GetMaxAcceleration，再 +0.5 会逐帧涨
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
}

void ConstraintProjection::ControlBounds(const Control& u_prev, const double v,
                                         Control* const lo,
                                         Control* const hi) const {
  *lo = u_min_;
  *hi = u_max_;
  // a 是本步的有效运动学加速度。把 v_next >= 0 显式放进前推可行域，
  // 避免静止时保留负加速度，再靠速度钳位形成无法起步的平坦区。
  (*lo)(0) = std::max((*lo)(0), -v / dt_);
  // 车速下限只为防除零，低速本来就不靠它限转向。
  const double wheel_base = truck_config_.tractor_config().wheel_base();
  const double v2 = std::max(v * v, 1.0);
  const double max_step = kLatJerkLimit * wheel_base * dt_ / v2;
  const double unwind_step =
      std::min(kUnwindLatJerkLimit * wheel_base * dt_ / v2,
               kUnwindSteerWheelRate / 180.0 * M_PI /
                   truck_config_.tractor_config().steer_ratio() * dt_);
  // 朝 0 那一侧是回正，按回正步长放宽，最多放到 0；越过 0 又是加横向力。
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
  // 半平面数量典型 2~4 条（路沿两条 + 障碍物），角度分散，几轮循环投影就够。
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
    const pnc::Vec2d& xy_point, const double ego_heading, const int step,
    LateralBounds* const bounds) const {
  if (frame == nullptr || reference_line_info == nullptr || bounds == nullptr ||
      !std::isfinite(xy_point.x()) || !std::isfinite(xy_point.y()) ||
      !std::isfinite(ego_heading)) {
    return false;
  }
  const auto& reference_line = reference_line_info->reference_line();

  // 所有横向量都以查询点在本参考线上的投影点为原点。道路宽度优先从物理
  // 车道中心线读取；编队虚拟线没有可靠的道路边界。
  const pnc::PathPoint proj =
      reference_line.GetReferencePoint(xy_point.x(), xy_point.y());
  const pnc::Vec2d proj_xy(proj.x(), proj.y());
  const auto lane_info = FindLaneCenterReferenceLine(frame, proj_xy);
  pnc::SLPoint proj_sl;
  const bool has_lane =
      lane_info != nullptr &&
      lane_info->reference_line().XYToSL(proj_xy, &proj_sl);
  const ReferenceLine& road_line = has_lane ? lane_info->reference_line()
                                            : reference_line;
  // 只有地图车道给的路宽才是真路沿。编队虚拟线的路宽是按半条车道拍出来的。
  const bool road_from_map =
      road_line.platoon_property().type ==
      PlatooningRefLineProperty::Type::LANE_CENTER_LINE;

  // 固定当前航向，把后轴点沿本候选参考线法向平移 delta，下面每个采样点都给出
  // 一个 delta 区间，求交集就是可行区间。
  const Position n_ref(-std::sin(proj.theta()), std::cos(proj.theta()));
  const Position o(proj.x(), proj.y());
  // proj 就是投影脚点，法向投影即 XYToSL 的 l，不必再查一次。
  const double ref_l = n_ref.dot(Position(xy_point.x(), xy_point.y()) - o);
  if (!std::isfinite(ref_l)) {
    return false;
  }
  bounds->ref_l = ref_l;
  bounds->proj_point = o;
  bounds->proj_normal = n_ref;
  bounds->road_from_map = road_from_map;

  // 真路沿才按四个车身角点收边界，斜行的车长投影和变宽路段都能覆盖到。虚拟线
  // 的路宽只有半条车道，8 米长的车贴不住一条弯的历史路径，再套轮廓包络只会算
  // 出空集，所以只按参考点扣硬间距。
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
  // 右转车道的右路沿常画得偏外，右侧改认车道线，不留硬间距。单独收一份，最后
  // 不收得比种子更紧：种子压线时照原逻辑这一步会整个停用边界。
  double turn_min = delta_min;
  double turn_max = delta_max;
  bool tightened = false;
  // 车身外缘出车道线 kAvoidOverLine 为止，只有地图车道才收。
  double lane_cap_min = delta_min;
  double lane_cap_max = delta_max;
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

    if (has_lane_width) {
      shift_range(lane_left + kAvoidOverLine, lane_right + kAvoidOverLine, &lo,
                  &hi);
      lane_cap_min = std::max(lane_cap_min, lo);
      lane_cap_max = std::min(lane_cap_max, hi);
    }
  }
  // 只有编队虚拟线时，再按车身四角收一层真实软边界，和虚拟车道取更紧的。
  // 9999 就是领航车走的线，到边界不足半车宽说明领航车车身压过了这条边界，
  // 这一处不收、只留虚拟车道。硬边界另按真实折线建，这里不管。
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

  // 避让上限。本参考线上的车（领航车）车身还在车道内就按车道线收；已出车道时
  // 只收车道线会跟不上它，改为每侧取车道和虚拟车道外扩后更宽的那个。
  bool leader_inside_lane = road_from_map;
  if (has_lane) {
    double lane_left = 0.0;
    double lane_right = 0.0;
    double lead_left = 0.0;
    double lead_right = 0.0;
    road_line.GetLaneWidth(proj_sl.s(), &lane_left, &lane_right);
    TractorLateralReach(
        truck_config_,
        proj.theta() - road_line.GetReferencePoint(proj_sl.s()).theta(),
        &lead_left, &lead_right);
    leader_inside_lane = proj_sl.l() + lead_left <= lane_left &&
                         proj_sl.l() - lead_right >= -lane_right;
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
  // 路沿更紧时以路沿为准；不比查询点更紧，否则种子自己就越界。
  const double cap_min = std::max(avoid_min, delta_min);
  const double cap_max = std::min(avoid_max, delta_max);
  bounds->avoid_min = ref_l + std::min(0.0, cap_min);
  bounds->avoid_max = ref_l + std::max(0.0, cap_max);
  bounds->avoid_out_min = std::max(0.0, cap_min);
  bounds->avoid_out_max = std::max(0.0, -cap_max);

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

void ConstraintProjection::CutInSteps(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const ConstraintObstacle& obs, int* const entry, int* const deep) const {
  *entry = -1;
  *deep = -1;
  if (reference_line_info == nullptr || obs.obstacle_ptr == nullptr) {
    return;
  }
  // 横向进程读感知原始预测，不读 obs.prediction：后者是 EUDM 的协同推演，切入
  // 车被它减速拖后，横向也跟着滞后，切入就判不出来。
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
  // 已压在走廊里的也算：锥桶靠速度排除，同车道前车靠夹角排除。
  const int last = std::min(horizon_, obs.last_step);
  for (int i = 0; i <= last; ++i) {
    if (!RawEdgeL(ref_line, obs, i, &pose, &s, &edge_l) ||
        edge_l >= half_width) {
      continue;
    }
    // 夹角按该处参考线切向算，不按自车航向：转弯时同向车对自车航向夹角也大。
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

double ConstraintProjection::LonGapNow(const ConstraintObstacle& obs,
                                       const std::vector<State>& X_ref,
                                       double* const dv) const {
  // 速度差取纵向分量，正值是它比自车快
  *dv = obs.prediction[0](3) * std::cos(obs.prediction[0](2) - X_ref[0](2)) -
        X_ref[0](3);
  return LonGapAt(obs, X_ref, 0);
}

double ConstraintProjection::LonGapAt(const ConstraintObstacle& obs,
                                      const std::vector<State>& X_ref,
                                      const int step) const {
  if (static_cast<int>(ego_footprints_.geo.size()) <= step ||
      ego_footprints_.geo[step].empty()) {
    return -std::numeric_limits<double>::infinity();
  }
  // 车头到目标近端的纵向间距，等于两者轮廓沿航向最小投影之和。不用
  // geo_polys：远处目标那一步被剪枝了。
  const State& o = obs.prediction[step];
  const Position t(std::cos(X_ref[step](2)), std::sin(X_ref[step](2)));
  double obs_min = std::numeric_limits<double>::infinity();
  for (const auto& q : PlaceOutline(obs.body_local, o(0), o(1), o(2))) {
    obs_min = std::min(obs_min, t.dot(q));
  }
  double ego_min = std::numeric_limits<double>::infinity();
  for (const auto& e : ego_footprints_.geo[step]) {
    ego_min = std::min(ego_min, t.dot(e));
  }
  return obs_min + ego_min - t.dot(X_ref[step].head<2>());
}

bool ConstraintProjection::StaysAhead(const ConstraintObstacle& obs,
                                      const std::vector<State>& X_ref) const {
  // 只领先车头零点几米、斜着往里挤的还得管：至少领先一个纵向余量（L4-38629）
  const double margin =
      SpeedDependentLonMargin(config_.constraint_config(), X_ref[0](3));
  double dv = 0.0;
  if (!(LonGapNow(obs, X_ref, &dv) > margin) || dv <= 0.0) {
    return false;
  }
  // 预测里它会减速、被自车追上的不算
  const int last = std::min(horizon_, static_cast<int>(kAheadCheckTime / dt_));
  for (int i = 1; i <= last; ++i) {
    if (!(LonGapAt(obs, X_ref, i) > margin)) {
      return false;
    }
  }
  return true;
}

int ConstraintProjection::PassAheadStep(
    const ConstraintObstacle& obs, const std::vector<State>& X_ref) const {
  const double margin =
      SpeedDependentLonMargin(config_.constraint_config(), X_ref[0](3));
  const int last = std::min(horizon_, static_cast<int>(kFasterPassTime / dt_));
  for (int i = 1; i <= last; ++i) {
    if (LonGapAt(obs, X_ref, i) > margin) {
      return i;
    }
  }
  return -1;
}

double ConstraintProjection::ApproachSpeed(
    const ReferenceLineInfo& ref_info, const ConstraintObstacle& obs) const {
  if (approaching_ == nullptr || obs.obstacle_ptr == nullptr) {
    return 0.0;
  }
  const auto it = approaching_->find(
      ApproachKey(ref_info.reference_line().id(), obs.obstacle_ptr->id()));
  return it == approaching_->end() ? 0.0 : it->second;
}

bool ConstraintProjection::IsClosingCutIn(
    const ConstraintObstacle& obs, const std::vector<State>& X_ref,
    int* const contact_step) const {
  *contact_step = 1;
  if (closing_ == nullptr) {
    return false;
  }
  const auto it = closing_->find(obs.obstacle_ptr->id());
  if (it == closing_->end()) {
    return false;
  }
  // 按现在的横向速度贴到车身之前，它不靠自车刹车就整个到了车头前面，才是切
  // 进来；和自车差不多快、还并排挤着的照余量让，不然自车不躲它就一直贴过来。
  double dv = 0.0;
  const double lon_gap = LonGapNow(obs, X_ref, &dv);
  const double lat_gap = std::max(0.0, LateralGapAtStart(obs, X_ref[0]));
  const double t_in = lat_gap / it->second;
  const double gap = lon_gap + dv * t_in;
  *contact_step = pnc::Clamp(static_cast<int>(std::ceil(t_in / dt_)), 1,
                             horizon_);
  ADEBUG << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id()
         << " closes in at " << it->second << "m/s, lat_gap=" << lat_gap
         << "m, lon_gap=" << lon_gap << "m, dv=" << dv << "m/s, gap in "
         << t_in << "s=" << gap << "m, wall from step " << *contact_step;
  return t_in <= kClosingContactTime && gap >= 0.0;
}

double ConstraintProjection::SideClosingSpeed(const ConstraintObstacle& obs,
                                              const State& x0,
                                              const int side) const {
  if (closing_ == nullptr) {
    return 0.0;
  }
  const auto it = closing_->find(obs.obstacle_ptr->id());
  if (it == closing_->end()) {
    return 0.0;
  }
  // 车身相撞时可能换边，绕到它靠过来的方向上就不是在躲它了。
  const Position n0(-std::sin(x0(2)), std::cos(x0(2)));
  const Position to_obs = obs.prediction[0].head<2>() - x0.head<2>();
  return side * n0.dot(to_obs) < 0.0 ? it->second : 0.0;
}

double ConstraintProjection::MinGapWhenBraking(
    const ConstraintObstacle& obs, const std::vector<State>& X_ref,
    const int step) const {
  double dv = 0.0;
  const double lon_gap = LonGapNow(obs, X_ref, &dv);
  if (!std::isfinite(lon_gap)) {
    return lon_gap;
  }
  // 自车更快时车距在 -dv/a 时刻最小。
  const double t_min = std::max(step * dt_, -dv / kLonDecelLimit);
  return lon_gap + dv * t_min + 0.5 * kLonDecelLimit * t_min * t_min;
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
  // 从 i=1 起：i=0 是固定初始状态，绕哪边都改不了它。MaxPenetration 和
  // AppendObstacleHalfPlanes 已经是这个口径。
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
  // 死区内的重叠也算，否则输出多几厘米就被拒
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

bool ConstraintProjection::LateralClearAtStart(const ConstraintObstacle& obs,
                                               const State& x0) const {
  return LateralGapAtStart(obs, x0) > 0.0;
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

  // 只量车身多边形的实际重叠。车身撞上一步都不能忍，不设时长门槛。
  double worst_penetration = kConflictDeadBand;
  int worst_idx =
      WorstConflictStep(obs.geo_polys, X_ref, &worst_penetration, nullptr,
                        &out.first_step, &out.conflict_steps);

  // 车身撞不上，再看横向余量够不够：够就完全不管，不够只做贴让。
  const bool body_conflict = worst_idx >= 0;
  double crowding = kConflictDeadBand;
  if (!body_conflict) {
    // 跟在前车后面时余量不足只是跟车距离不够，交给纵向，别叫横向去让
    std::vector<char> skip(obs.is_lead.size(), 0);
    for (int i = 1; i <= horizon_; ++i) {
      if (obs.is_lead[i] == 0 || !obs.geo_polys[i].valid) {
        continue;
      }
      const Position t_ego(std::cos(X_ref[i](2)), std::sin(X_ref[i](2)));
      if (-SupportValue(obs.geo_polys[i], -t_ego) >
          t_ego.dot(X_ref[i].head<2>())) {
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

  // 车尾领先车头超过纵向余量、比自车快、前 3 s 也没被追上：并进来也是到前面
  // 去，不躲也不刹，进了车道按前车跟（L4-39426、L4-39408）。
  if (!body_conflict && StaysAhead(obs, X_ref)) {
    out.squeeze = false;
    out.reason = Reason::kAheadFaster;
    return out;
  }

  // 横穿目标不绕，刹得住就停下等它过去；刹不住再走横向。
  const int cross_step = CrossingStep(reference_line_info, obs);
  if (cross_step >= 0) {
    const double gap = MinGapWhenBraking(obs, X_ref, cross_step);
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

  // 冲突开始那一步它不在自车前面、又比自车快，就是它从后面超上来。判据与
  // 上面 skip 同一口径，geo_polys 已含自车轮廓，比的是它的尾沿。
  const int first_idx = out.first_step;
  const Position t_first(std::cos(X_ref[first_idx](2)),
                         std::sin(X_ref[first_idx](2)));
  const ConvexCollisionPoly& geo_first =
      obs.geo_polys[first_idx].valid ? obs.geo_polys[first_idx]
                                     : obs.collision_polys[first_idx];
  if (-SupportValue(geo_first, -t_first) <=
      t_first.dot(X_ref[first_idx].head<2>())) {
    // 正值是它比自车快。按此刻的速度比：种子一刹，冲突推远，那一步种子已经
    // 慢了，比自车慢的车也显得更快，被当成超车不让（L4-41839）。
    const State& obs_now = obs.prediction[0];
    out.dv = obs_now(3) * std::cos(obs_now(2) - X_ref[0](2)) - X_ref[0](3);
    // 无车道线时它从后面超上来：横向是它的事，自车不让。没有车道线截住避让
    // 量，按余量让会一路把自车推向另一侧；预测里它并进来撞上车身也一样，
    // 种子已经撞上的那几步出口检查不拿它判拒（L4-38285）。
    if (frame != nullptr && frame->ego_lane_id().empty() && out.dv > 0.0) {
      out.reason = Reason::kLanelessOvertaker;
      out.seed_overlap_step = SeedOverlapStep(obs, X_ref);
      return out;
    }
    out.faster = !obs.vulnerable() && out.dv >= kFasterPassMinDv;
  }

  // 车身不撞、预测里切进参考线的，远近按切进那一步判：余量开始不够的那一步
  // 随预测抖，卡在门槛两边就一帧刹一帧不刹（L4-38811）。
  int entry_step = -1;
  int deep_step = -1;
  if (!body_conflict) {
    CutInSteps(reference_line_info, obs, &entry_step, &deep_step);
  }
  const int conflict_step = std::max(out.first_step, entry_step);

  // 远端才冲突、眼下不在路径上的车不绕也不刹（L4-38731）。挤压车贴在旁边，
  // 照原样守侧；静止目标的位置是准的，照常提前避让。
  // 2.0–2.5 s 才冲突、实际没往参考线横移的（预测线沿地图并道弯进来，车不动）
  // 也按远处处理，真在并线的照常让（L4-38811）。没车道线时不加这条。
  const double conflict_time = conflict_step * dt_;
  const bool unconfirmed =
      conflict_time >= kCutInConfirmTime && conflict_time < kFarConflictTime &&
      approaching_ != nullptr && frame != nullptr &&
      !frame->ego_lane_id().empty() && reference_line_info != nullptr &&
      ApproachSpeed(*reference_line_info, obs) <= 0.0;
  if (!out.squeeze && !IsStationary(obs) &&
      (conflict_time >= kFarConflictTime || unconfirmed) &&
      LateralClearAtStart(obs, X_ref[0])) {
    if (unconfirmed) {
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
      // 能让多少交给墙的可达上限，不按"来不来得及"整个丢掉。
      out.reason = Reason::kBriefCrowding;
      return out;
    }
    closing = out.squeeze && IsClosingCutIn(obs, X_ref, &contact_step);
    // 要切进自车这条路的目标，横向让不掉，交给纵向减速。切得浅的照余量冲突让。
    if (entry_step >= 0) {
      const double gap = deep_step >= 0
                             ? MinGapWhenBraking(obs, X_ref, deep_step)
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

  // 挤压车正往自车这边靠：预测常还是车道保持，补余量会一路把自车推向另一侧。
  // 当它要切进来，减速让它进来（L4-39285）。纵向墙从贴上那步建：那时它已
  // 领先够远就不用刹，不够才按差多少慢慢减（L4-39551）。
  if (closing) {
    out.action = Action::kYield;
    out.reason = Reason::kClosingSqueeze;
    out.closing = true;
    out.lon_wall_step = contact_step;
    return out;
  }

  // 种子不一定为它减速（EUDM 的前车可能还是领航车），自己建纵向墙退到它后面，
  // 没退到之前守在这一侧。墙从切进来那步建：几秒后才切、又比自车快的，那时
  // 早已领先够远，不用现在刹（L4-39776）。
  if (cut_in) {
    out.action = Action::kYield;
    out.reason = Reason::kCutIn;
    out.lon_wall_step = entry_step;
    return out;
  }

  // 横向范围要取冲突时刻的：切入目标此刻还在隔壁车道。取不到几何时，只是余
  // 量不够的照原样让，车身相撞的交给纵向。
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

  // 必须与路沿半平面共用同一套边界，否则会定出一个自己都实现不了的方向。
  if (static_cast<int>(step_bounds_ok_.size()) != horizon_ + 1 ||
      !step_bounds_ok_[worst_idx]) {
    return no_geometry();
  }
  LateralBounds bounds = step_bounds_[worst_idx];
  // 起点恢复余量那边也加了，这边不加就会把其实走得通的一侧判死。
  const Position recovery = RoadRecovery(worst_idx);
  bounds.motion_min -= recovery(0);
  bounds.motion_max += recovery(1);
  bounds.avoid_min -= recovery(0);
  bounds.avoid_max += recovery(1);

  // 过去时要留出舒适余量，只留硬间距就会贴着它并排开。
  double margin = SpeedDependentLatMargin(config_.constraint_config(),
                                          X_ref[0](3), obs.vulnerable());
  if (IsStaticSmall(obs)) {
    margin = std::max(0.0, margin - kSmallLatMarginCut);
  }
  const double pass_half_width =
      0.5 * truck_config_.tractor_config().width() + margin;

  // 从障碍物某一侧过去，自车参考点需要到达的横向位置。
  const double need_l_left = sl_boundary.end_l() + pass_half_width;
  const double need_l_right = sl_boundary.start_l() - pass_half_width;
  // 避让上限有没有地图都判：无图时它是虚拟车道外扩，不是半条车道的伪路宽。
  out.side_min = std::max(bounds.motion_min, bounds.avoid_min);
  out.side_max = std::min(bounds.motion_max, bounds.avoid_max);
  // 挤压车：路沿按多留后的算，余量和路沿放不下就提前减速退到它后面，不两边挤。
  if (out.squeeze) {
    const Position extra_rec =
        initial_extra_violation_ * RecoveryDecay(worst_idx);
    out.side_min = std::max(out.side_min, bounds.road_min - recovery(0) +
                                              bounds.road_extra - extra_rec(0));
    out.side_max = std::min(out.side_max, bounds.road_max + recovery(1) -
                                              bounds.road_extra + extra_rec(1));
  }
  const bool left_feasible = need_l_left <= out.side_max;
  const bool right_feasible = need_l_right >= out.side_min;

  // 只是余量不够时不换边：车身本来不撞，换到另一侧反而要横穿它。
  if (body_conflict) {
    if (out.side > 0 && !left_feasible && right_feasible) {
      out.side = -1;
    } else if (out.side < 0 && !right_feasible && left_feasible) {
      out.side = 1;
    }
  }
  out.need_l = out.side > 0 ? need_l_left : need_l_right;

  // 上限内留不出余量就不硬挤：守在这一侧，减速退到它后面。侧方静止目标车身
  // 不撞就只让横向，不为它刹车。
  const bool side_feasible = out.side > 0 ? left_feasible : right_feasible;
  const int pass_step =
      !side_feasible && out.faster && !body_conflict &&
              !SeedMovesToward(X_ref, worst_idx, -out.side)
          ? PassAheadStep(obs, X_ref)
          : -1;
  if (side_feasible) {
    out.action = Action::kPass;
    if (out.squeeze) {
      out.squeeze_close_speed = SideClosingSpeed(obs, X_ref[0], out.side);
    }
  } else if (pass_step > 0) {
    // 比自车快、只是余量不够的车，自车不刹它也会到前面去，刹车换不来横向余
    // 量：让它先走，到了前面再按前车跟。往它那边靠的候选照常让，否则它不吃
    // 让行减速，在评估里反超被选中，路径往车那边跳（L4-38702、L4-39846）。
    out.action = Action::kYield;
    out.reason = Reason::kFasterPass;
    out.lon_wall_step = pass_step;
    ADEBUG << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id()
           << " is faster by " << out.dv << "m/s, gets ahead at step "
           << pass_step << ", let it pass";
  } else {
    // 车身左右都放不下、种子又撞上车头前的目标：绕不过去，停到它后面。EUDM 没
    // 看它时（如 polygon）种子一路穿过去，只退不够（L4-42326）。
    const bool body_blocked = need_l_left - margin > out.side_max &&
                              need_l_right + margin < out.side_min;
    if (body_conflict && body_blocked && !out.squeeze && !out.faster &&
        LonGapAt(obs, X_ref, 0) > 0.0) {
      out.action = Action::kStop;
    } else {
      out.action = !body_conflict && IsStationary(obs) ? Action::kPass
                                                       : Action::kYield;
    }
    out.reason = Reason::kNoRoom;
    out.early_retreat = out.action == Action::kYield;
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

// 约束硬度排序，冲突时软的先让：路沿 > 车身硬间距 > 障碍物舒适余量、路沿多留
// 的那层 > 保持车道。后两级分别由 AppendRoadHalfPlanes 和 RelaxInfeasibleSteps
// 让位，路沿硬间距永不退。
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
  crossing_yield_ids_.clear();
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
        // 多留那层单独记，起点在里面时只放它，硬边界不跟着放宽。
        initial_extra_violation_
            << std::max(0.0, lo + bounds.road_extra - bounds.ref_l) -
                   initial_road_violation_(0),
            std::max(0.0, bounds.ref_l - hi + bounds.road_extra) -
                initial_road_violation_(1);
      }
    }
  }

  // 逐步边界只算一次。种子出避让上限超过硬间距的一侧，从那一步起停用上限、
  // 只留路沿，和车道线、路沿的停用同一口径。自车还没进参考线所在车道时
  // （跟领航车换道），第 0 步就停用。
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
           << treat.faster << " close=" << treat.squeeze_close_speed;
    if (treat.action == ObstacleTreatment::Action::kGuard) {
      AppendSideGuardHalfPlanes(obs, X_ref);
      continue;
    }
    if (treat.action == ObstacleTreatment::Action::kStop) {
      crossing_yield_ids_.push_back(obs.obstacle_ptr->id());
    }
    // 让行时 EUDM 推演的"对方会让"不成立；挤压车已经换过原始预测
    if (treat.action == ObstacleTreatment::Action::kYield && !treat.squeeze) {
      UseRawPrediction(&obs);
    }
    AppendObstacleHalfPlanes(obs, X_ref);
  }

  // 路沿两条追加在最后，前面这些都是障碍物的墙。
  for (int i = 0; i <= horizon_; ++i) {
    step_obstacle_planes_[i] = static_cast<int>(step_half_planes_[i].size());
  }
  AppendRoadHalfPlanes(frame, reference_line_info, X_ref);
  RelaxInfeasibleSteps(X_ref);
  // 硬边界单独一组，先按种子建，求解器再按当前轨迹重建。
  PrepareHardBoundary(reference_line_info, X_ref);
  UpdateHardBoundaryPlanes(X_ref);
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
  // 硬边界：每步要往里挪多少按横向算，再向前后线性摊开，种子提前慢慢靠过去，
  // 不在鼻端一步挪一米、车跟不上。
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
  // 航向按挪过的点重算，速度不动。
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

  // 每步横向最多挪多少。卡车横移只能靠往前开，按种子走过的弧长先打满再
  // 回正（¼κs²）封顶：纵向归 EUDM，墙不能逼优化器加速去换横移。
  std::vector<double> lat_reach(horizon_ + 1, 0.0);
  // 纵向让行时每步最多比种子少走多少：按 kLonDecelLimit 刹停为止，无空间让行
  // 按 kNoRoomRetreatDecel。
  std::vector<double> retreat(horizon_ + 1, 0.0);
  const double v0 = std::max(0.0, X_ref[0](3));
  const double decel =
      treat.early_retreat ? kNoRoomRetreatDecel : kLonDecelLimit;
  const double t_stop = v0 / decel;
  double seed_s = 0.0;
  for (int i = 1; i <= horizon_; ++i) {
    seed_s += (X_ref[i].head<2>() - X_ref[i - 1].head<2>()).norm();
    const double t = i * dt_;
    lat_reach[i] = std::min(0.5 * kLatAccelLimit * t * t,
                            0.25 * kappa_max_ * seed_s * seed_s);
    // 外推的墙要够得着：近端要得比转角速率能动的多，求解器判越墙停滞提前退出，
    // 后面够得着的墙也没用上（L4-42350）。
    if (treat.squeeze_close_speed > 0.0) {
      lat_reach[i] = std::min(lat_reach[i], kLatJerkLimit * t * t * t / 6.0);
    }
    const double tb = std::min(t, t_stop);
    const double brake_s = v0 * tb - 0.5 * decel * tb * tb;
    retreat[i] = std::max(0.0, seed_s - brake_s);
  }
  // 挤压车此刻的车身净距，封顶到横向余量。
  const double hold_clear =
      treat.squeeze && obs.geo_polys[0].valid
          ? pnc::Clamp(SignedDistance(obs.geo_polys[0], X_ref[0].head<2>()),
                       0.0,
                       SpeedDependentLatMargin(config_.constraint_config(),
                                               X_ref[0](3), obs.vulnerable()))
          : 0.0;
  // 碰撞多边形已含纵向余量，跟车时距只补超出的部分。
  const double closing_extra_gap =
      treat.closing
          ? std::max(0.0, kClosingHeadway * v0 -
                              SpeedDependentLonMargin(
                                  config_.constraint_config(), X_ref[0](3)))
          : 0.0;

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
    // 斜墙的可达距离按横纵分量摊。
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

    // 纵向让行：刹得住就停在碰撞多边形近端之前，刹不住就不再往前扎。只在它
    // 横向挡着种子的步建墙，横穿过去后不再要求停。贴边让行时，退不到它后面
    // 的步还并排着，横向墙照加。挤压车退得到也照加：真退到它后面之前它还贴
    // 在旁边，不能先往它那边回。
    // 挤压车从贴上那步起按已并进来算：原始预测还是车道保持，不看它挡没挡着；
    // 墙按跟车时距往后挪，差多少减多少。
    bool behind = false;
    if (treat.lon_wall() && i >= treat.lon_wall_step) {
      const double side = n_ego.dot(p_ref);
      if (treat.closing || (side <= SupportValue(full, n_ego) &&
                            side >= -SupportValue(full, -n_ego))) {
        const double rear = -SupportValue(full, -t_ego) - closing_extra_gap;
        const double seed = t_ego.dot(p_ref);
        behind = rear >= seed - retreat[i];
        // 无空间让行退不到的步也先退：只在远端压墙，跟踪不减速的种子会把刹车
        // 拖到最后再刹满。
        const double wall = behind                ? rear
                            : treat.early_retreat ? seed - retreat[i]
                                                  : seed;
        append(-t_ego, -wall);
        if (behind && !treat.squeeze) {
          continue;
        }
      }
      if (!treat.lateral_wall()) {
        continue;
      }
    }

    // 法向取"从碰撞多边形最近点指向种子"，读出贴合障碍物几何的墙。挤压车和
    // 比自车快的车只守横向净距，用纯横向：它斜着切进来时法向后倾，横向让不
    // 开就变成按缺口十几倍往后退，刹到底（L4-39846）。纵向让多少归上面的纵向墙。
    const Position n_side = treat.side > 0 ? n_ego : -n_ego;
    Position n = n_side;
    const Position sep = p_ref - NearestPointOnConvex(geo, p_ref);
    if (!treat.squeeze && !treat.faster && sep.norm() > 1e-6 &&
        SignedDistance(geo, p_ref) > 0.0) {
      const Position n_geo = sep.normalized();
      const double lon = n_geo.dot(t_ego);
      const Position t_obs(std::cos(obs.prediction[i](2)),
                           std::sin(obs.prediction[i](2)));
      if (n_geo.dot(n_side) >= -kSideEps && std::abs(lon) <= kSideEps) {
        n = n_geo;
      } else if (!obs.obstacle_ptr->is_occ() && n_geo.dot(n_side) > 0.0 &&
                 std::abs(n_geo.dot(t_obs)) <= kSideEps) {
        // 贴着它侧面：纯横向会把远端车角算进来，太斜就转到上限。
        const double lon_c =
            std::copysign(std::min(std::abs(lon), kSideMaxLon), lon);
        n = lon_c * t_ego + std::sqrt(1.0 - lon_c * lon_c) * n_side;
      }
    }

    const double support = SupportValue(full, n);

    append(n, support);
    if (treat.squeeze) {
      // 挤压车不能比现在更近。可达量从种子算，种子往它那边走时近端的墙也跟
      // 着让，这里按当前净距托住。
      HalfPlane& h = step_half_planes_[i].back();
      h.b = std::max(h.b,
                     std::min(support, SupportValue(geo, n) + hold_clear));
      // 一直并排挤的车：墙按它现在的横速外推，封顶到避让上限和路沿多留的余量。
      if (treat.squeeze_close_speed > 0.0 && step_bounds_ok_[i]) {
        const LateralBounds& b = step_bounds_[i];
        const double cap_l =
            treat.side > 0
                ? std::min({b.motion_max, b.avoid_max,
                            b.road_max - b.road_extra})
                : std::max({b.motion_min, b.avoid_min,
                            b.road_min + b.road_extra});
        const double pushed =
            support +
            treat.squeeze_close_speed * std::min(i * dt_, kSqueezeCloseTime);
        h.b = std::max(h.b, std::min({pushed, n.dot(p_ref) + lat_reach[i],
                                      n.dot(b.proj_point +
                                            b.proj_normal * cap_l)}));
      }
      // 要切进来的挤压车：最多守住自车此刻在参考线上的横向位置，它的并道预测
      // 和补余量都不把自车往另一侧推。还并排的步，净距不到 kClosingMinClear
      // 才让到这个净距。
      if (treat.closing && step_bounds_ok_[i]) {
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
      if (treat.lon_wall() && i >= treat.lon_wall_step) {
        step_squeeze_yield_[i] = 1;
      }
    }
  }
}

void ConstraintProjection::AppendSideGuardHalfPlanes(
    const ConstraintObstacle& obs, const std::vector<State>& X_ref) {
  int guarded_steps = 0;
  for (int i = 1; i <= horizon_; ++i) {
    const ConvexCollisionPoly& full = obs.collision_polys[i];
    if (!full.valid) {
      continue;
    }
    const Position p_ref = X_ref[i].head<2>();
    if (SignedDistance(full, p_ref) > kConflictRange) {
      continue;
    }
    const Position n_ego(-std::sin(X_ref[i](2)), std::cos(X_ref[i](2)));
    const ConvexCollisionPoly& geo =
        obs.geo_polys[i].valid ? obs.geo_polys[i] : full;
    // 种子整个在它左边或右边、余量也够时才建；前后错开的步不管，纵向归 EUDM。
    for (const double side : {1.0, -1.0}) {
      const Position n = side * n_ego;
      const double b = SupportValue(full, n);
      if (n.dot(p_ref) < b) {
        continue;
      }
      step_half_planes_[i].push_back({n, b});
      step_relaxed_b_[i].push_back(
          std::min(b, SupportValue(geo, n) + kRoadBoundsLimitBuffer));
      ++guarded_steps;
      break;
    }
  }
  if (guarded_steps > 0) {
    ADEBUG << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id()
           << " side guard on " << guarded_steps << " steps";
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
  for (int i = 1; i <= horizon_; ++i) {
    if (!step_bounds_ok_[i]) {
      // 这一步取不到可信边界：掉头时参考线会转到与车道近乎正交，匹配上的车道
      // 已经不是自车要走的那条。当成"这里没有信息"跳过，不能把整个候选判死。
      step_road_[i].valid = true;
      ++bound_missing_steps_;
      continue;
    }
    LateralBounds bounds = step_bounds_[i];
    const Position recovery = RoadRecovery(i);
    bounds.road_min -= recovery(0);
    bounds.road_max += recovery(1);
    bounds.motion_min -= recovery(0);
    bounds.motion_max += recovery(1);
    bounds.avoid_min -= recovery(0);
    bounds.avoid_max += recovery(1);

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

    // 在 X_ref[i] 的投影点处把路沿线性化，让它和障碍物在同一个交集里求解。

    // 车道线是偏好，障碍物间距是安全约束：冲突时车道线退到障碍物要求的位置。
    // 墙的法向和路沿法向不重合，原点投影得用墙自己的法向，拿 n 代会越算越偏。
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
    // 让也只让到避让上限。它和判绕行侧别用的是同一份，方向定了走廊就建得出。
    // 没有地图车道时上限是按领航车线拍的虚拟车道，领航车变道它就挪进旁边车
    // 道，不能拿它把自车往障碍物身上挤：墙要多少让多少。
    if (bounds.road_from_map) {
      min_l = std::max(min_l, bounds.avoid_min);
      max_l = std::min(max_l, bounds.avoid_max);
    }
    // 区间为空：折到中点，让这一步仍然有解。留空集只会让 z-update 每轮都投不
    // 进去，而路沿的退让下界等于原值，RelaxInfeasibleSteps 退不动。
    if (max_l < min_l) {
      min_l = max_l = 0.5 * (max_l + min_l);
    }
    // 路沿那层单独折一次。只有来自地图的边界才是硬的，折了才算真的路窄放不下
    // 车身；虚拟线那份照样建半平面塑形，但不参与出口拒绝。
    double road_lo_l = bounds.road_min;
    double road_hi_l = bounds.road_max;
    if (road_hi_l < road_lo_l) {
      road_lo_l = road_hi_l = 0.5 * (road_lo_l + road_hi_l);
      if (bounds.road_from_map) {
        ++road_too_narrow_steps_;
      }
    }
    // 地图路沿多留的那层是舒适余量：只收走廊，判侧别和出口验收不用它；和障碍
    // 物冲突时随障碍物舒适余量一起退，最多退回原走廊。
    // 正在退到挤压车后面、和它并排的步不多留：只减速，不往它那边挪。
    double soft_min = min_l;
    double soft_max = max_l;
    if (!step_squeeze_yield_[i]) {
      const Position extra_rec = initial_extra_violation_ * RecoveryDecay(i);
      soft_min = std::min(
          max_l,
          std::max(min_l, bounds.road_min + bounds.road_extra - extra_rec(0)));
      soft_max = std::max(
          soft_min,
          std::min(max_l, bounds.road_max - bounds.road_extra + extra_rec(1)));
    }
    // 路沿只允许起点恢复余量；不能再按未来种子做可达性裁剪，否则种子出路
    // 会把硬边界一起带出去。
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
    // 硬边界不扣种子越界：种子越过路沿，输出也不许跟着越。远端种子常来自领航车
    // 预测、会甩出路外，只约束不拒。
    double hard_viol = 0.0;
    if (exact_hard) {
      std::vector<Position> offsets;
      TractorCornerOffsets(X[i](2), &offsets);
      for (const auto& side : hard_sides_) {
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
    // 只有地图给的路沿才是硬边界。没地图时边界是编队虚拟线拍出来的，拿它拒
    // 候选会把弯道跟车整帧毙掉，越界量归到 lane 那档只报不拒。
    if (!rb.road_hard) {
      continue;
    }
    const double under = rb.road_lo - proj;
    const double over = proj - rb.road_hi;
    const double viol = std::max(under, over);
    // 种子越界到硬间距以内是允许的（超了这一步的边界就已经停用），所以只追究
    // 输出比种子多出来的那部分，否则种子擦着边界走的候选会被 1~3cm 毙掉。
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
  const auto& cc = config_.constraint_config();
  const double v = X_ref[0](3);
  const double lon_margin = SpeedDependentLonMargin(cc, v);
  const double lat_margin = SpeedDependentLatMargin(cc, v);
  const EgoFootprints ego =
      MakeEgoFootprints(truck_config_, X_ref, lon_margin, lat_margin);
  const double ego_reach =
      EgoCollisionReach(truck_config_, lon_margin, lat_margin);
  // OCC 用另一套余量，有 OCC 障碍物时才建。
  EgoFootprints occ_ego;
  double occ_reach = 0.0;
  bool occ_ego_built = false;

  ego_footprints_ = ego;
  ego_reach_ = ego_reach;
  occ_footprints_ = EgoFootprints();
  occ_reach_ = 0.0;
  small_footprints_ = EgoFootprints();
  small_reach_ = 0.0;
  vulnerable_footprints_ = EgoFootprints();
  vulnerable_reach_ = 0.0;

  // 复用判据要比后向伸出，预先算好，别在每 (障碍物, 步) 上重算。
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
    const bool is_occ = obs.obstacle_ptr->is_occ();
    if (is_occ && !occ_ego_built) {
      occ_ego = MakeEgoFootprints(truck_config_, X_ref, kLonSafetyMarginOcc,
                                  kLatSafetyMarginOcc);
      occ_reach = EgoCollisionReach(truck_config_, kLonSafetyMarginOcc,
                                    kLatSafetyMarginOcc);
      occ_ego_built = true;
      occ_footprints_ = occ_ego;
      occ_reach_ = occ_reach;
    }
    const bool is_small = !is_occ && IsStaticSmall(obs);
    if (is_small && small_footprints_.full.empty()) {
      const double small_lat = std::max(0.0, lat_margin - kSmallLatMarginCut);
      small_footprints_ =
          MakeEgoFootprints(truck_config_, X_ref, lon_margin, small_lat);
      small_reach_ = EgoCollisionReach(truck_config_, lon_margin, small_lat);
    }
    const bool is_vulnerable = !is_occ && obs.vulnerable();
    if (is_vulnerable && vulnerable_footprints_.full.empty()) {
      const double vulnerable_lat = SpeedDependentLatMargin(cc, v, true);
      vulnerable_footprints_ =
          MakeEgoFootprints(truck_config_, X_ref, lon_margin, vulnerable_lat);
      vulnerable_reach_ =
          EgoCollisionReach(truck_config_, lon_margin, vulnerable_lat);
    }
    const EgoFootprints& fp = is_occ          ? occ_ego
                              : is_small      ? small_footprints_
                              : is_vulnerable ? vulnerable_footprints_
                                              : ego;

    // 逐步剪枝半径，与 ObstacleSelector::IsRelevant 同源：碰撞多边形含在以障碍物
    // 位姿为心、两者外接半径之和为半径的圆内，√2 是 SignedDistance 作为真实距离
    // 下界的最坏比值。超出这个半径的步，下游建墙（> kConflictRange 即跳过）和
    // 穿透判定都不会用到，建了也是白建。
    const double prune_r = (is_occ          ? occ_reach
                            : is_small      ? small_reach_
                            : is_vulnerable ? vulnerable_reach_
                                            : ego_reach) +
                           obs.circumradius + M_SQRT2 * kConflictRange +
                           kStepPruneDriftMargin;
    const double prune_r_sq = prune_r * prune_r;

    // 上一个真正建过的步，用于静止障碍物的复用。
    int cached = -1;
    const int last = std::min(horizon_, obs.last_step);
    for (int i = 0; i <= last; ++i) {
      if ((obs.prediction[i].head<2>() - X_ref[i].head<2>()).squaredNorm() >
          prune_r_sq) {
        continue;
      }
      // 障碍物没动、自车航向也没变，多边形就是同一个，直接拷贝省掉一次归并。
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
  const bool is_occ = obs->obstacle_ptr->is_occ();
  const EgoFootprints& fp = is_occ                ? occ_footprints_
                            : IsStaticSmall(*obs) ? small_footprints_
                            : obs->vulnerable()   ? vulnerable_footprints_
                                                  : ego_footprints_;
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
  // 没有车道线时没有"挤进自车车道"可言
  if (frame == nullptr || frame->ego_lane_id().empty()) {
    return;
  }
  const Position p0 = X_ref[0].head<2>();
  const Position t0(std::cos(X_ref[0](2)), std::sin(X_ref[0](2)));
  const double along = t0.dot(p0);
  for (auto& obs : obstacles_) {
    if (obs.obstacle_ptr == nullptr ||
        obs.obstacle_ptr->is_occ() || obs.geo_polys.empty() ||
        !obs.geo_polys[0].valid) {
      continue;
    }
    const double margin = SpeedDependentLatMargin(
        config_.constraint_config(), X_ref[0](3), obs.vulnerable());
    // 自车参考点落在 Minkowski 多边形的纵向跨度内，就是两车身纵向有重叠。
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
  // 锥桶水马这类路障、指示牌、杆子、静态小物体；车、人、动物会动，不算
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
  // 只留种子包围盒附近的那一段，环形匝道绕回来的远处不要。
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
    // 包围盒里第一个点到最后一个点，前后各多带一个点保住线段。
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
    // EM 的边界点按道路方向排：左边界路在右手，右边界路在左手。不按车头判
    // 方向，掉头时车头早就转过去了。
    side.road_on_right = left;
    // 规划起点（后轴）已在这条边界外面，这一侧本帧不用，不往回拉：掉头从豁口
    // 出去后 EM 还给原来那条路（L4-40979）。不分类型，从虚拟段出去也算；只有
    // 车角压线时照常收回。
    double start_dist = 0.0;
    Position start_n = Position::Zero();
    pnc::RoadBoundaryPointType start_type = pnc::ROAD_BOUNDARY_TYPE_NONE;
    if (BoundaryDistance(side, start, &start_dist, &start_n, &start_type) &&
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
    hard_sides_.push_back(std::move(side));
  };
  add_side(geometry->left, geometry->left_types, true);
  add_side(geometry->right, geometry->right_types, false);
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
  // 两端都是硬类型这段才算硬，取近端点的类型；路沿接虚拟边界的那段整段按虚拟
  // 算，路沿只到最后一个路沿点，不往路口开口里伸半段（L4-41306）。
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
  // 最近点落在拐点上：两侧法向的平分线判内外；在路内就按到拐点的距离算，
  // 鼻端这种凸进来的拐点才不会把延长线当边界。
  constexpr double kVertexU = 1e-6;
  if (best_u <= kVertexU || best_u >= 1.0 - kVertexU) {
    const bool at_start = best_u <= kVertexU;
    const Position v = c - q;
    if (!(at_start ? seg > 0 : seg + 2 < pts.size())) {
      // 折线到头了，外面没有边界：只按到端点的距离算，不拿延长线判出界，
      // 否则路沿断开处转弯会被拦住。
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

double ConstraintProjection::MaxPenetration(const std::vector<State>& X,
                                           const bool geo,
                                           std::vector<double>* const step_depth) {
  double max_depth = 0.0;
  if (step_depth != nullptr) {
    step_depth->assign(X.size(), 0.0);
  }
  if (static_cast<int>(X.size()) != horizon_ + 1) {
    return max_depth;
  }
  std::vector<PolyPoint> body;
  for (auto& obs : obstacles_) {
    if (static_cast<int>(obs.collision_polys.size()) != horizon_ + 1 ||
        static_cast<int>(obs.geo_polys.size()) != horizon_ + 1) {
      continue;
    }
    const bool is_occ =
        obs.obstacle_ptr != nullptr && obs.obstacle_ptr->is_occ();
    const bool is_small = !is_occ && IsStaticSmall(obs);
    const bool is_vulnerable = !is_occ && obs.vulnerable();
    const EgoFootprints& fp = is_occ          ? occ_footprints_
                              : is_small      ? small_footprints_
                              : is_vulnerable ? vulnerable_footprints_
                                              : ego_footprints_;
    // 碰撞多边形含在以障碍物位姿为心、两者外接半径之和为半径的圆内，圆外必然
    // 无穿透。这是补建的判据，比剪枝那个半径紧（不含 √2 和漂移余量）。
    const double reach = (is_occ          ? occ_reach_
                          : is_small      ? small_reach_
                          : is_vulnerable ? vulnerable_reach_
                                          : ego_reach_) +
                         obs.circumradius;
    const double reach_sq = reach * reach;
    // 从 i=1 起：i=0 是固定初始状态，约束不施加在那里。
    const int last = std::min(horizon_, obs.last_step);
    for (int i = 1; i <= last; ++i) {
      if (!obs.collision_polys[i].valid) {
        // 这一步被剪枝跳过了。剪枝按 X_ref 判，这里查的是优化解 X_，两者偏差够
        // 大时仍可能撞上，所以要补一次判定，够得着就把多边形补建出来。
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
      const ConvexCollisionPoly& poly =
          geo ? obs.geo_polys[i] : obs.collision_polys[i];
      if (!poly.valid) {
        continue;
      }
      const double d = SignedDistance(poly, X[i].head<2>());
      if (d < 0.0) {
        max_depth = std::max(max_depth, -d);
        if (step_depth != nullptr) {
          (*step_depth)[i] = std::max((*step_depth)[i], -d);
        }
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
  out.full = out.body = out.crossing_full = invalid;
  out.rejected = true;
  if (static_cast<int>(X.size()) != horizon_ + 1) {
    return out;
  }
  for (const auto& state : X) {
    if (!state.allFinite()) {
      return out;
    }
  }
  const auto& cc = config_.constraint_config();
  const double v = X[0](3);
  const double lon_margin = SpeedDependentLonMargin(cc, v);
  const double lat_margin = SpeedDependentLatMargin(cc, v);
  const EgoFootprints ego =
      MakeEgoFootprints(truck_config_, X, lon_margin, lat_margin);
  const double ego_reach =
      EgoCollisionReach(truck_config_, lon_margin, lat_margin);
  // OCC 用另一套余量，有 OCC 障碍物时才建。
  EgoFootprints occ_ego;
  double occ_reach = 0.0;
  bool occ_ego_built = false;
  // 行人、骑车人余量多留，有这类障碍物时才建。
  EgoFootprints vulnerable_ego;
  double vulnerable_reach = 0.0;

  double full_max = 0.0;
  double body_max = 0.0;
  double crossing_max = 0.0;
  std::vector<PolyPoint> body;
  ConvexCollisionPoly poly;
  for (const auto& obs : obstacles_) {
    // 退化轮廓在 BuildCollisionPolygons 里也是跳过，这里同样跳过：为一个坏
    // 障碍物毙掉整帧候选不合适。
    if (obs.body_local.size() < 3 ||
        static_cast<int>(obs.prediction.size()) != horizon_ + 1) {
      continue;
    }
    const bool is_occ =
        obs.obstacle_ptr != nullptr && obs.obstacle_ptr->is_occ();
    if (is_occ && !occ_ego_built) {
      occ_ego = MakeEgoFootprints(truck_config_, X, kLonSafetyMarginOcc,
                                  kLatSafetyMarginOcc);
      occ_reach = EgoCollisionReach(truck_config_, kLonSafetyMarginOcc,
                                    kLatSafetyMarginOcc);
      occ_ego_built = true;
    }
    const bool is_vulnerable = !is_occ && obs.vulnerable();
    if (is_vulnerable && vulnerable_ego.full.empty()) {
      const double vulnerable_lat = SpeedDependentLatMargin(cc, v, true);
      vulnerable_ego =
          MakeEgoFootprints(truck_config_, X, lon_margin, vulnerable_lat);
      vulnerable_reach =
          EgoCollisionReach(truck_config_, lon_margin, vulnerable_lat);
    }
    const EgoFootprints& fp = is_occ          ? occ_ego
                              : is_vulnerable ? vulnerable_ego
                                              : ego;
    const bool is_crossing =
        obs.obstacle_ptr != nullptr &&
        std::find(crossing_yield_ids_.begin(), crossing_yield_ids_.end(),
                  obs.obstacle_ptr->id()) != crossing_yield_ids_.end();
    // 碰撞多边形含在以障碍物位姿为心、两者外接半径之和为半径的圆内，圆外必然
    // 无穿透。与 MaxPenetration 的补建判据同源。
    const double reach = (is_occ          ? occ_reach
                          : is_vulnerable ? vulnerable_reach
                                          : ego_reach) +
                         obs.circumradius;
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
      // 含余量的多边形都没进去，纯车身更不会，geo 那次归并可以省掉。
      if (d_full >= 0.0) {
        continue;
      }
      full_max = std::max(full_max, -d_full);
      if (is_crossing) {
        crossing_max = std::max(crossing_max, -d_full);
      }
      // 不让的后方超车和远端冲突，种子已经撞上的步不算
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
  out.crossing_full = crossing_max;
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
