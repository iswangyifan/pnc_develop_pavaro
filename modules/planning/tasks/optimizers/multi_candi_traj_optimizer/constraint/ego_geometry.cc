/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/ego_geometry.h"

#include <algorithm>
#include <cmath>

#include "common/math/math_utils.h"
#include "common/truck_state/truck_state_provider.h"

namespace deepway {
namespace planning {

double SpeedDependentLatMargin(const ConstraintConfig& config,
                               const double ego_speed) {
  const double base = config.lat_safety_margin();
  constexpr double v_low = 30.0 / 3.6;
  constexpr double v_high = 60.0 / 3.6;
  constexpr double kExtra = 0.4;
  if (ego_speed <= v_low) {
    return base;
  }
  if (ego_speed >= v_high) {
    return base + kExtra;
  }
  return base + (ego_speed - v_low) / (v_high - v_low) * kExtra;
}

double SpeedDependentLonMargin(const ConstraintConfig& config,
                               const double ego_speed) {
  const double base = config.lon_safety_margin();
  // 停车间距。多边形已经含了两车车身，这是车头到车尾的净距。
  constexpr double kStandstillGap = 1.0;
  constexpr double kFullMarginSpeed = 30.0 / 3.6;
  if (base <= kStandstillGap) {
    return base;
  }
  const double r = pnc::Clamp(ego_speed / kFullMarginSpeed, 0.0, 1.0);
  return kStandstillGap + (base - kStandstillGap) * r;
}

double EgoCollisionReach(const pnc::TruckConfig& truck, const double lon_margin,
                         const double lat_margin) {
  const auto& cfg = truck.tractor_config();
  // 参考点在后轴，最远角点在车头外侧。
  const double lon =
      0.5 * cfg.length() + cfg.rear_axle_to_center() + lon_margin;
  const double lat = 0.5 * cfg.width() + lat_margin;
  return std::hypot(lon, lat);
}

EgoFootprints MakeEgoFootprints(const pnc::TruckConfig& truck,
                                const std::vector<State>& X_ref,
                                const double lon_margin,
                                const double lat_margin) {
  const auto& cfg = truck.tractor_config();
  const double half_len = 0.5 * cfg.length();
  const double half_wid = 0.5 * cfg.width();
  const double center_offset = cfg.rear_axle_to_center();
  const bool jointed = pnc::TruckStateProvider::is_trailer_jointed();

  // 后向只需车尾不刮蹭，不含跟车距离。挂车没接进来，挂上时用前向余量替补长度；
  // 盒子是刚体，按真实长度加长会在绕行时扫出过大面积。
  const double body_l_half_rear = jointed ? half_len + lon_margin : half_len;
  const double full_l_half_rear =
      jointed ? body_l_half_rear : body_l_half_rear + kRearClearBuffer;

  EgoFootprints out;
  out.full.reserve(X_ref.size());
  out.geo.reserve(X_ref.size());
  for (const auto& x : X_ref) {
    out.full.push_back(BuildReflectedEgoFootprint(x(2), half_len + lon_margin,
                                                  full_l_half_rear,
                                                  half_wid + lat_margin,
                                                  center_offset));
    // 几何版：纯车身。读绕行法向和量实际重叠只应看物理量。
    out.geo.push_back(BuildReflectedEgoFootprint(
        x(2), half_len, body_l_half_rear, half_wid, center_offset));
    // 这里规范化一次，Minkowski 热路径就不用对每个障碍物重复做。
    NormalizeConvex(&out.full.back());
    NormalizeConvex(&out.geo.back());
  }
  return out;
}

}  // namespace planning
}  // namespace deepway
