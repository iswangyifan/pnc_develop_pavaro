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

constexpr double kTrailerFadeInSpeed = 25.0 / 3.6;  // m/s
constexpr double kTrailerFullSpeed = 55.0 / 3.6;    // m/s
// 大车并排压迫感强，且感知框常比轮廓远，横向多留（L4-42721）
constexpr double kLargeVehicleLatExtra = 0.2;  // m

double MaxRearReach(const pnc::TruckConfig& truck) {
  const auto& cfg = truck.tractor_config();
  const double tractor_rear = 0.5 * cfg.length() - cfg.rear_axle_to_center();
  if (!pnc::TruckStateProvider::is_trailer_jointed()) {
    return tractor_rear;
  }
  const auto& tr = truck.trailer_config();
  return std::max(tractor_rear, truck.tractor_rear_axle_to_hitch() +
                                    tr.front_axle_to_center() +
                                    tr.back_edge_to_center());
}

double RearReach(const pnc::TruckConfig& truck, const double ego_speed) {
  const auto& cfg = truck.tractor_config();
  const double tractor_rear = 0.5 * cfg.length() - cfg.rear_axle_to_center();
  const double r = pnc::Clamp(
      (ego_speed - kTrailerFadeInSpeed) /
          (kTrailerFullSpeed - kTrailerFadeInSpeed),
      0.0, 1.0);
  return tractor_rear + r * (MaxRearReach(truck) - tractor_rear);
}

double SpeedDependentLatMargin(const ConstraintConfig& config,
                               const double ego_speed, const bool vulnerable,
                               const bool large) {
  const double base = config.lat_safety_margin();
  // 低速窄车道中旁车贴线时余量过大会引起制动，车辆低速少留（L4-40030）
  const double v_low = vulnerable ? 30.0 / 3.6 : 10.0 / 3.6;
  const double v_high = vulnerable ? 60.0 / 3.6 : 70.0 / 3.6;
  const double low = vulnerable ? base + 0.3 : base;
  const double high = base + 0.7;
  const double r = pnc::Clamp((ego_speed - v_low) / (v_high - v_low), 0.0, 1.0);
  const double margin = low + r * (high - low);
  // 大车多留的部分不超过高速余量：高速再加，超宽车旁会让不开而刹车（L4-43359）
  return large ? std::min(margin + kLargeVehicleLatExtra, high) : margin;
}

double SpeedDependentLonMargin(const ConstraintConfig& config,
                               const double ego_speed) {
  const double base = config.lon_safety_margin();
  // 停车间距：自车车头到前车车尾的净距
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
  const double front =
      0.5 * cfg.length() + cfg.rear_axle_to_center() + lon_margin;
  const double rear = MaxRearReach(truck) + kRearClearBuffer;
  const double lat = 0.5 * cfg.width() + lat_margin;
  return std::hypot(std::max(front, rear), lat);
}

EgoFootprints MakeEgoFootprints(const pnc::TruckConfig& truck,
                                const std::vector<State>& X_ref,
                                const double lon_margin,
                                const double lat_margin) {
  const auto& cfg = truck.tractor_config();
  const double half_len = 0.5 * cfg.length();
  const double half_wid = 0.5 * cfg.width();
  const double center_offset = cfg.rear_axle_to_center();

  EgoFootprints out;
  out.full.reserve(X_ref.size());
  out.geo.reserve(X_ref.size());
  for (const auto& x : X_ref) {
    const double rear = center_offset + RearReach(truck, x(3));
    out.full.push_back(BuildReflectedEgoFootprint(
        x(2), half_len + lon_margin, rear + kRearClearBuffer,
        half_wid + lat_margin, center_offset));
    // 几何版：仅车身，用于取绕行法向和计算实际重叠
    out.geo.push_back(BuildReflectedEgoFootprint(x(2), half_len, rear, half_wid,
                                                 center_offset));
    // 这里规范化一次，Minkowski 热路径就不用对每个障碍物重复做。
    NormalizeConvex(&out.full.back());
    NormalizeConvex(&out.geo.back());
  }
  return out;
}

}  // namespace planning
}  // namespace deepway
