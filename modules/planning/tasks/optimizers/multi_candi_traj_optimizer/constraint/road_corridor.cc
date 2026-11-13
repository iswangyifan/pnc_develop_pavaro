/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/road_corridor.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/constraint_params.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/math/math_utils.h"

#include <cmath>
#include <algorithm>
#include <limits>

namespace deepway {
namespace planning {
namespace {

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

// 起点已有越界（路沿、车道线）的恢复：按种子路程收回，路程取起点车速行驶
// kRoadReturnTime 与 kRoadReturnDist 中较大者（L4-41502）。
constexpr double kRoadReturnTime = 2.0;   // s
constexpr double kRoadReturnDist = 15.0;  // m

// 选路沿基准车道线的门槛：允许超出车道边线的量，以及往前必须还剩的长度。
constexpr double kLaneRefLateralMargin = 0.5;    // m
constexpr double kLaneRefMinRemainLength = 30.0; // m

}  // namespace

void RoadCorridor::Init(const MultiCandiTrajOptimizerConfig& config) {
  truck_config_ = pnc::TruckConfigProvider::GetConfig();
  horizon_ = config.horizon();
  dt_ = config.time_step();
}

void RoadCorridor::Reset() {
  recovery_.road.setZero();
  recovery_.extra.setZero();
  recovery_.s.clear();
  road_too_narrow_steps_ = 0;
  bound_missing_steps_ = 0;
  dropped_ = Dropped();
  steps_.assign(horizon_ + 1, StepRoad());
  hard_sides_.clear();
}

void RoadCorridor::Build(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::vector<State>& X_ref, std::vector<StepWalls>* const walls) {
  recovery_.dist =
      std::max(kRoadReturnTime * std::max(0.0, X_ref[0](3)), kRoadReturnDist);
  hard_buffer_ =
      kHardBoundaryBufferLow +
      (kHardBoundaryBuffer - kHardBoundaryBufferLow) *
          pnc::Clamp((X_ref[0](3) - kHardBufferLowSpeed) /
                         (kHardBufferHighSpeed - kHardBufferLowSpeed),
                     0.0, 1.0);
  recovery_.s.assign(horizon_ + 1, 0.0);
  for (int i = 1; i <= horizon_; ++i) {
    recovery_.s[i] = recovery_.s[i - 1] +
                     (X_ref[i].head<2>() - X_ref[i - 1].head<2>()).norm();
  }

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
        recovery_.road << std::max(0.0, lo - bounds.ref_l),
            std::max(0.0, bounds.ref_l - hi);
        // 多留层单独记录，起点在其中时只放宽该层，硬边界不放宽
        recovery_.extra
            << std::max(0.0, lo + bounds.road_extra - bounds.ref_l) -
                   recovery_.road(0),
            std::max(0.0, bounds.ref_l - hi + bounds.road_extra) -
                recovery_.road(1);
      }
    }
  }

  // 种子越出避让上限超过硬间距的一侧，从该步起停用上限、只留路沿；自车尚未进入
  // 参考线所在车道时（跟领航车换道）从第 0 步停用。
  for (int i = 0; i <= horizon_ && reference_line_info != nullptr; ++i) {
    LateralBounds& b = steps_[i].bounds;
    if (!ComputeLateralBounds(frame, reference_line_info,
                              pnc::Vec2d(X_ref[i](0), X_ref[i](1)),
                              X_ref[i](2), i, &b)) {
      continue;
    }
    steps_[i].ok = true;
    if (dropped_.avoid_min < 0 &&
        b.avoid_out_min > kRoadBoundsLimitBuffer) {
      dropped_.avoid_min = i;
    }
    if (dropped_.avoid_max < 0 &&
        b.avoid_out_max > kRoadBoundsLimitBuffer) {
      dropped_.avoid_max = i;
    }
    if (dropped_.avoid_min >= 0) {
      b.avoid_min = std::min(b.ref_l, b.road_min);
    }
    if (dropped_.avoid_max >= 0) {
      b.avoid_max = std::max(b.ref_l, b.road_max);
    }
  }
  if (dropped_.avoid_min >= 0 || dropped_.avoid_max >= 0) {
    ADEBUG << "[MultiCandiOpt] seed leaves the avoid cap, dropped right@"
           << dropped_.avoid_min << " left@" << dropped_.avoid_max;
  }

  // 硬边界先按种子建，求解器再按当前轨迹重建
  PrepareHardBoundary(reference_line_info, X_ref);
  UpdateHardBoundaryPlanes(X_ref, walls);
}

void RoadCorridor::TractorLateralReach(const pnc::TruckConfig& truck,
                                               const double psi,
                                               double* const left,
                                               double* const right) {
  const auto& cfg = truck.tractor_config();
  const double front = 0.5 * cfg.length() + cfg.rear_axle_to_center();
  const double rear = 0.5 * cfg.length() - cfg.rear_axle_to_center();
  const double half_w = 0.5 * cfg.width();
  const double sn = std::sin(psi);
  const double cs = std::abs(std::cos(psi));
  *left = (sn >= 0.0 ? front * sn : rear * -sn) + half_w * cs;
  *right = (sn <= 0.0 ? front * -sn : rear * sn) + half_w * cs;
}

bool RoadCorridor::ProjectCorner(const ReferenceLine& line,
                                         const PolyPoint& corner,
                                         const Position& n_ref,
                                         pnc::SLPoint* const sl,
                                         double* const scale) {
  if (!line.XYToSL(pnc::Vec2d(corner.x(), corner.y()), sl)) {
    return false;
  }
  const pnc::PathPoint proj = line.GetReferencePoint(sl->s());
  *scale =
      Position(-std::sin(proj.theta()), std::cos(proj.theta())).dot(n_ref);
  return !(std::abs(*scale) < kLaneYieldNormalDot);
}

void RoadCorridor::ShiftRange(const double right_l,
                                      const double left_l,
                                      const double corner_l,
                                      const double scale, double* const lo,
                                      double* const hi) {
  *lo = (right_l - corner_l) / scale;
  *hi = (left_l - corner_l) / scale;
  if (*lo > *hi) {
    std::swap(*lo, *hi);
  }
}

std::shared_ptr<ReferenceLineInfo>
RoadCorridor::FindLaneCenterReferenceLine(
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

bool RoadCorridor::ComputeLateralBounds(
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
    double scale = 0.0;
    double left_width = 0.0;
    double right_width = 0.0;
    // 投不上或两条线在此处近乎正交说明匹配错车道，不能用该边界生成约束。
    if (!ProjectCorner(road_line, corner, n_ref, &corner_sl, &scale) ||
        !road_line.GetRoadWidth(corner_sl.s(), &left_width, &right_width) ||
        !std::isfinite(left_width) || !std::isfinite(right_width)) {
      return false;
    }
    double lo = 0.0;
    double hi = 0.0;
    ShiftRange(-(right_width - kRoadBoundsLimitBuffer),
               left_width - kRoadBoundsLimitBuffer, corner_sl.l(), scale, &lo,
               &hi);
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
      ShiftRange(-lane_right, left_width - kRoadBoundsLimitBuffer,
                 corner_sl.l(), scale, &lo, &hi);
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
      double scale = 0.0;
      double lane_left = 0.0;
      double lane_right = 0.0;
      if (!ProjectCorner(cap_line, corner, n_ref, &corner_sl, &scale) ||
          !cap_line.GetLaneWidth(corner_sl.s(), &lane_left, &lane_right)) {
        continue;
      }
      double lo = 0.0;
      double hi = 0.0;
      ShiftRange(-lane_right - kAvoidOverLine, lane_left + kAvoidOverLine,
                 corner_sl.l(), scale, &lo, &hi);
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
      double scale = 0.0;
      double left_width = 0.0;
      double right_width = 0.0;
      pnc::RoadBoundaryPointType left_type = pnc::ROAD_BOUNDARY_TYPE_NONE;
      pnc::RoadBoundaryPointType right_type = pnc::ROAD_BOUNDARY_TYPE_NONE;
      if (!ProjectCorner(road_line, corner, n_ref, &corner_sl, &scale) ||
          !road_line.GetRoadBoundary(corner_sl.s(), &left_width, &right_width,
                                     &left_type, &right_type)) {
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
      double lo = 0.0;
      double hi = 0.0;
      ShiftRange(right_l, left_l, corner_sl.l(), scale, &lo, &hi);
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

void RoadCorridor::AppendRoadHalfPlanes(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::vector<State>& X_ref, std::vector<StepWalls>* const walls) {
  if (reference_line_info == nullptr) {
    return;
  }
  for (int i = 1; i <= horizon_; ++i) {
    if (!steps_[i].ok) {
      // 该步取不到可信边界（如掉头时参考线与车道近乎正交），视为无信息跳过，
      // 不拒绝候选。
      steps_[i].built.valid = true;
      ++bound_missing_steps_;
      continue;
    }
    const LateralBounds bounds = RecoveredBounds(i);

    // 种子出界说明领航车已经开出了这条车道/这条路（路口、地图缺失、地图过时），
    // 边界在这儿不再成立。从这一步起停用它，而不是撑开边界去容纳种子——后者会
    // 让任何一个坏种子把硬边界一路拖出去。停用是一次性的，中途不再接回来。
    StepRoadBound& rb = steps_[i].built;
    rb.valid = true;
    const Position& o = bounds.proj_point;
    const Position& n = bounds.proj_normal;
    rb.n = n;
    rb.proj_point = o;
    if (dropped_.lane < 0 &&
        (bounds.ref_l < bounds.motion_min - kRoadBoundsLimitBuffer ||
         bounds.ref_l > bounds.motion_max + kRoadBoundsLimitBuffer)) {
      dropped_.lane = i;
    }
    if (dropped_.road < 0 &&
        (bounds.ref_l < bounds.road_min - kRoadBoundsLimitBuffer ||
         bounds.ref_l > bounds.road_max + kRoadBoundsLimitBuffer)) {
      dropped_.road = i;
    }
    if (dropped_.road >= 0) {
      continue;
    }
    // 只出了车道线：退回路沿，路沿本身还有效。
    const bool keep_lane = dropped_.lane < 0;
    double min_l = keep_lane ? bounds.motion_min : bounds.road_min;
    double max_l = keep_lane ? bounds.motion_max : bounds.road_max;

    // 在 X_ref[i] 的投影点处线性化路沿，与障碍物墙一起求交集

    // 车道线是偏好、障碍物间距是安全约束，冲突时车道线退让到墙要求的位置；墙与路沿
    // 法向不重合，换算需用墙自身的法向。
    for (const Wall& h : (*walls)[i].fixed) {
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
    if (!(*walls)[i].no_edge_extra) {
      double extra_lo = 0.0;
      double extra_hi = 0.0;
      ExtraEdges(i, bounds, &extra_lo, &extra_hi);
      soft_min = std::min(max_l, std::max(min_l, extra_lo));
      soft_max = std::max(soft_min, std::min(max_l, extra_hi));
    }
    // 路沿只放宽起点恢复余量，不按未来种子做可达性裁剪
    Wall lower;
    lower.n = n;
    lower.b = n.dot(o) + soft_min;
    lower.b_floor = n.dot(o) + min_l;
    Wall upper;
    upper.n = -n;
    upper.b = -n.dot(o) - soft_max;
    upper.b_floor = -n.dot(o) - max_l;
    (*walls)[i].fixed.push_back(lower);
    (*walls)[i].fixed.push_back(upper);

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

Position RoadCorridor::RoadRecovery(const int step) const {
  return recovery_.road * RecoveryDecay(step);
}

RoadCorridor::LateralBounds RoadCorridor::RecoveredBounds(
    const int step) const {
  LateralBounds b = steps_[step].bounds;
  const Position recovery = RoadRecovery(step);
  b.road_min -= recovery(0);
  b.road_max += recovery(1);
  b.motion_min -= recovery(0);
  b.motion_max += recovery(1);
  b.avoid_min -= recovery(0);
  b.avoid_max += recovery(1);
  return b;
}

// 下面三处都在回答"这一侧参考点最多能到哪"，取的边界层不同，公式沿用原样：
//   SideRange：判绕行侧。恢复后的车道、避让上限，挤压车再加多留层，再加硬边界。
//   PushCap：横速外推的墙。未恢复的车道、避让上限、多留层，不看硬边界。
//   AppendRoadHalfPlanes：建路沿墙。车道线先让墙，再截避让上限，再多留。
void RoadCorridor::SideRange(const int step, const bool squeeze,
                                     const Position& p_ref,
                                     const std::vector<StepWalls>& walls,
                                     double* const lo,
                                     double* const hi) const {
  const LateralBounds bounds = RecoveredBounds(step);
  // 避让上限无论有无地图都判，无图时为虚拟车道外扩
  *lo = std::max(bounds.motion_min, bounds.avoid_min);
  *hi = std::min(bounds.motion_max, bounds.avoid_max);
  // 挤压车：路沿按多留后计算，放不下余量时提前减速退到其后方
  if (squeeze) {
    double extra_lo = 0.0;
    double extra_hi = 0.0;
    ExtraEdges(step, bounds, &extra_lo, &extra_hi);
    *lo = std::max(*lo, extra_lo);
    *hi = std::min(*hi, extra_hi);
  }
  // 计入真实硬边界：路宽层只扣 0.3 m，硬边界另按车身四角留间距，不计会误判可通过
  // （L4-41503）。
  double hard_lo = 0.0;
  double hard_hi = 0.0;
  HardLateralRange(step, p_ref, bounds, walls, &hard_lo, &hard_hi);
  *lo = std::max(*lo, hard_lo);
  *hi = std::min(*hi, hard_hi);
}

double RoadCorridor::PushCap(const int step, const int side) const {
  const LateralBounds& b = steps_[step].bounds;
  return side > 0
             ? std::min({b.motion_max, b.avoid_max, b.road_max - b.road_extra})
             : std::max({b.motion_min, b.avoid_min, b.road_min + b.road_extra});
}

void RoadCorridor::HardLateralRange(const int step,
                                            const Position& p_ref,
                                            const LateralBounds& b,
                                            const std::vector<StepWalls>& walls,
                                            double* const lo,
                                            double* const hi) const {
  // 参考点沿参考线法向平移 d：n·(p + d·n_ref) >= b，每条半平面给出 d 的上界或
  // 下界（四角按该步航向固定）。
  double d_lo = -std::numeric_limits<double>::infinity();
  double d_hi = std::numeric_limits<double>::infinity();
  if (step >= 0 && step < static_cast<int>(walls.size())) {
    for (const Wall& h : walls[step].hard) {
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

void RoadCorridor::ExtraEdges(const int step, const LateralBounds& b,
                                      double* const lo,
                                      double* const hi) const {
  // 起点在多留层内时只放宽该层，硬路沿不放宽
  const Position extra_rec = recovery_.extra * RecoveryDecay(step);
  *lo = b.road_min + b.road_extra - extra_rec(0);
  *hi = b.road_max - b.road_extra + extra_rec(1);
}

double RoadCorridor::RecoveryDecay(const int step) const {
  const double t =
      step >= 0 && step < static_cast<int>(recovery_.s.size())
          ? pnc::Clamp(recovery_.s[step] / recovery_.dist, 0.0, 1.0)
          : pnc::Clamp(step * dt_ / kRoadReturnTime, 0.0, 1.0);
  // smoothstep 的首尾斜率为零，避免起点立即要求非零的横向回收速度。
  return 1.0 - t * t * (3.0 - 2.0 * t);
}

RoadCorridor::RoadCheck RoadCorridor::CheckRoadViolation(
    const std::vector<State>& X, const bool exact_hard,
    const std::vector<StepWalls>& walls) const {
  RoadCheck out;
  const double invalid = std::numeric_limits<double>::infinity();
  if (static_cast<int>(X.size()) != horizon_ + 1 ||
      static_cast<int>(steps_.size()) != horizon_ + 1) {
    out.road = out.excess = out.lane = out.heading_extra = invalid;
    out.rejected = out.lane_exceeded = true;
    return out;
  }
  for (int i = 1; i <= horizon_; ++i) {
    const StepRoadBound& rb = steps_[i].built;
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
    } else if (i < static_cast<int>(walls.size())) {
      for (const Wall& h : walls[i].hard) {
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

bool RoadCorridor::IsHardRoadBoundary(
    const pnc::RoadBoundaryPointType type) {
  return type == pnc::ROAD_BOUNDARY_TYPE_CURB ||
         type == pnc::ROAD_BOUNDARY_TYPE_BARRIER ||
         type == pnc::ROAD_BOUNDARY_TYPE_NATURAL ||
         type == pnc::ROAD_BOUNDARY_TYPE_DITCH;
}

void RoadCorridor::TractorCornerOffsets(
    const double theta, std::vector<Position>* const offsets) const {
  const auto& tractor = truck_config_.tractor_config();
  const double center_offset = tractor.rear_axle_to_center();
  const std::vector<PolyPoint> corners = BuildBoxCorners(
      center_offset * std::cos(theta), center_offset * std::sin(theta), theta,
      0.5 * tractor.length(), 0.5 * tractor.width());
  offsets->assign(corners.begin(), corners.end());
}

void RoadCorridor::PrepareHardBoundary(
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

bool RoadCorridor::LeaderOutsideHardBoundary(
    const RoadBoundaryGeometry& geometry,
    const std::vector<Position>& leader_path, const double margin,
    double* const outside, bool* const left) {
  if (leader_path.size() < 2) {
    return false;
  }
  const Position& leader = leader_path.back();
  const auto check = [&](const std::vector<pnc::Vec2d>& points,
                         const std::vector<pnc::RoadBoundaryPointType>& types,
                         const bool is_left) {
    if (points.size() < 2 || types.size() != points.size()) {
      return false;
    }
    HardBoundarySide side;
    side.road_on_right = is_left;
    for (const auto& p : points) {
      side.points.emplace_back(p.x(), p.y());
    }
    side.types = types;
    double dist = 0.0;
    Position n = Position::Zero();
    pnc::RoadBoundaryPointType type = pnc::ROAD_BOUNDARY_TYPE_NONE;
    if (!BoundaryDistance(side, leader, &dist, &n, &type) ||
        !IsHardRoadBoundary(type) || dist > -margin) {
      return false;
    }
    const double to_end = std::min((leader - side.points.front()).norm(),
                                   (leader - side.points.back()).norm());
    if (to_end <= -dist + 1e-3) {
      return false;
    }
    // 领航车走过的路要从路沿段穿出去；从豁口等非硬段出去是正常掉头（L4-40979）
    bool hard = false;
    if (FirstCrossing(side, leader_path, &hard) < 0 || !hard) {
      return false;
    }
    *outside = -dist;
    *left = is_left;
    return true;
  };
  return check(geometry.left, geometry.left_types, true) ||
         check(geometry.right, geometry.right_types, false);
}

int RoadCorridor::SeedExitStep(const HardBoundarySide& side,
                                       const std::vector<State>& X_ref) {
  std::vector<Position> path;
  path.reserve(X_ref.size());
  for (const auto& x : X_ref) {
    path.push_back(x.head<2>());
  }
  bool hard = false;
  const int i = FirstCrossing(side, path, &hard);
  return i > 0 && !hard ? i : -1;
}

int RoadCorridor::FirstCrossing(const HardBoundarySide& side,
                                const std::vector<Position>& path,
                                bool* const hard) {
  const auto cross = [](const Position& a, const Position& b) {
    return a(0) * b(1) - a(1) * b(0);
  };
  const auto& pts = side.points;
  for (size_t i = 1; i < path.size(); ++i) {
    const Position p = path[i - 1];
    const Position r = path[i] - p;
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
      *hard = IsHardRoadBoundary(side.types[j]) &&
              IsHardRoadBoundary(side.types[j + 1]);
      return static_cast<int>(i);
    }
  }
  return -1;
}

bool RoadCorridor::HardBoundaryDistance(const HardBoundarySide& side,
                                                const Position& c,
                                                double* const dist,
                                                Position* const n) {
  pnc::RoadBoundaryPointType type = pnc::ROAD_BOUNDARY_TYPE_NONE;
  return BoundaryDistance(side, c, dist, n, &type) && IsHardRoadBoundary(type);
}

bool RoadCorridor::BoundaryDistance(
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

void RoadCorridor::UpdateHardBoundaryPlanes(
    const std::vector<State>& X, std::vector<StepWalls>* const walls) const {
  walls->resize(horizon_ + 1);
  for (StepWalls& step : *walls) {
    step.hard.clear();
  }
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
        Wall wall;
        wall.n = n;
        wall.b = n.dot(p) + margin - dist;
        wall.b_floor = wall.b;
        (*walls)[i].hard.push_back(wall);
      }
    }
  }
}

std::vector<RoadCorridor::StepBoundInfo>
RoadCorridor::GetStepBounds() const {
  std::vector<StepBoundInfo> result;
  result.reserve(steps_.size());
  for (const StepRoad& step : steps_) {
    result.push_back(step.built);
  }
  return result;
}

}  // namespace planning
}  // namespace deepway
