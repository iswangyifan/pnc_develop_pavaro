/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_SCENARIOS_PLATOON_TOLL_GATE_TOLL_GATE_UTIL_H_
#define PLANNING_SCENARIOS_PLATOON_TOLL_GATE_TOLL_GATE_UTIL_H_

#include <cmath>
#include <memory>
#include <string>

#include "common/frame/frame.h"
#include "common/reference_line_info/reference_line_info.h"
#include "planning_status.pb.h"
#include "scenario_config.pb.h"

namespace deepway {
namespace planning {
namespace toll_gate {

// 判定越过停止线的缓冲，避免刹停后的控制误差略微越线就被判为已通过
constexpr double kPassStopLineBuffer = 1.0;
// 收费杆一般在停止线后 2–3 m；非 ETC 放行后车头还在停止线后这段内看到落杆，要重新停车
constexpr double kNonEtcBarrierZone = 4.0;

// 当前帧的收费站通行上下文
struct TollGateContext {
  bool is_etc = false;            // 收费模式为 ETC
  bool barrier_lowered = false;   // 明确检测到收费杆可见且落下
  bool barrier_raised = false;    // 收费杆抬起，杆不可见时按抬起处理
  bool force_creep = false;       // 头车下发缓行指令，强制放行
  double ego_speed = 0.0;         // 自车车速
  double ego_front_edge_s = 0.0;  // 车头前端在参考线上的 s
  bool has_stop_line = false;     // 找到收费站停止线
  double stop_line_s = 0.0;       // 停止线在参考线上的 s
  double stop_line_offset = 0.0;  // 停车时车头前端相对停止线的偏移，正值为越过

  // 车头前端已越过停止线
  bool HasPassedStopLine() const {
    return has_stop_line &&
           ego_front_edge_s > stop_line_s + kPassStopLineBuffer;
  }

  // 车头前端的目标停车位置在参考线上的 s
  double target_stop_s() const { return stop_line_s + stop_line_offset; }

  // 车头已越过停止线和目标停车位置中靠前的那个，可以撤停车决策；
  // ETC 目标在停止线后，只看停止线会在停到位前就放行
  bool HasPassedStopTarget() const {
    const double pass_s = std::fmax(stop_line_s, target_stop_s());
    return has_stop_line && ego_front_edge_s > pass_s + kPassStopLineBuffer;
  }

  // 车头还没驶出收费杆所在区域（停止线后 kNonEtcBarrierZone 内）
  bool BeforeBarrierZoneEnd() const {
    return has_stop_line &&
           ego_front_edge_s < stop_line_s + kNonEtcBarrierZone;
  }
};

// 汇总当前帧的收费模式、收费杆状态与最近的收费站停止线
TollGateContext BuildTollGateContext(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    Frame* const frame, const pnc::ScenarioConfig& scenario_config);

// 按收费模式在停止线前/后建立停车决策，未找到停止线时不建停车墙
int BuildStopDecisionAtStopLine(
    const TollGateContext& context, const std::string& stop_wall_id,
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info);

// 计算本帧是否需要在收费站停止线处停车，并维护非 ETC 通道的驻停计时：
//   ETC   —— 仅收费杆落下（含杆不可见）时停车；
//   非 ETC —— 一律先停在停止线前，放行需同时满足「驻停时长够」与「收费杆持续
//             抬起 confirm 时间」；驻停期间出现过落杆则驻停时长要求为 min_stop。
//             放行后还没过收费杆又看到落杆，就近重新停车，停车位写回 context。
// 头车强制放行或车头驶过目标停车位置时放行，并为下一个收费站复位
bool UpdateTollGateStopDecision(TollGateContext* const context,
                                const pnc::ScenarioConfig& scenario_config,
                                PlatoonTollGateStatus* const status);

// 维护「ETC 通道车头已越过停止线」标志并返回本帧通行速度：
// ETC 越过停止线后限速通行，直到明确检测到收费杆抬起才恢复 target_creep_speed
double UpdateEtcPassCreepSpeed(const TollGateContext& context,
                               const pnc::ScenarioConfig& scenario_config,
                               PlatoonTollGateStatus* const status);

}  // namespace toll_gate
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_SCENARIOS_PLATOON_TOLL_GATE_TOLL_GATE_UTIL_H_
