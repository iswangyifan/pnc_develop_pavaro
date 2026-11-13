/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/platoon_toll_gate/toll_gate_util.h"

#include <cmath>
#include <limits>

#include "common/logger.h"
#include "common/time/time.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/util/util.h"
#include "platoon/platoon_instruction.h"

namespace deepway {
namespace planning {
namespace toll_gate {
namespace {

// 停止线横向匹配阈值
constexpr double kLateralDistanceThreshold = 5.0;
// 停止线可落在车头后方的基础距离，ETC 需越过停止线停车时按停车偏移放宽
constexpr double kBackSearchDistance = 1.0;
constexpr double kBackSearchBuffer = 2.5;
// 速度规划对虚拟停车墙固定保留 5m 缓冲(st_boundary_mapper.cc)，
// 停车决策点需要再往前推这段距离，车头前端才会停在期望位置
constexpr double kVirtualStopWallBuffer = 5.0;
// 收费站停车墙尺寸，宽度覆盖整个收费通道
constexpr double kStopWallLength = 0.5;
constexpr double kStopWallWidth = 12.0;
// 等待人工缴费的起始判据：已停稳且车头停在目标停车位置附近
constexpr double kStopSpeedThreshold = 0.3;
constexpr double kStopPositionTolerance = 2.0;
// 放行后又看到落杆时就近停车：按 1 m/s² 刹停，至少留 0.5 m
constexpr double kRestopDecel = 1.0;
constexpr double kRestopMinDistance = 0.5;
// 放行后落杆要连续这么久才重新停车。过杆时杆出视野会落/抬来回闪，单段 0.3–0.7 s（L4-44711）
constexpr double kRestopLoweredConfirmTime = 1.0;

// 车头前端在参考线上的 s
double GetEgoFrontEdgeS(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    Frame* const frame) {
  const auto& planning_start_point = frame->planning_start_point();
  pnc::SLPoint ego_sl;
  reference_line_info->reference_line().XYToSL(
      pnc::Vec2d(planning_start_point.path_point().x(),
                 planning_start_point.path_point().y()),
      &ego_sl);
  const auto& tractor_config =
      pnc::TruckConfigProvider::GetConfig().tractor_config();
  return ego_sl.s() + tractor_config.wheel_base() +
         tractor_config.front_overhang_length();
}

// 搜索横向最近的收费站停止线，允许其落在车头前端后方 back_search_distance 内
bool FindNearestStopLine(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    Frame* const frame, const double ego_front_edge_s,
    const double back_search_distance, double* const stop_line_s) {
  const auto& reference_line = reference_line_info->reference_line();
  double min_lateral_distance = std::numeric_limits<double>::infinity();
  bool find_valid_stop_line = false;
  for (const auto& stop_line : frame->toll_gate_stop_lines()) {
    pnc::SLPoint center_sl;
    reference_line.XYToSL(
        pnc::Vec2d(stop_line.mark_center().x(), stop_line.mark_center().y()),
        &center_sl);
    if (center_sl.s() < ego_front_edge_s - back_search_distance) {
      continue;
    }
    if (std::fabs(center_sl.l()) > kLateralDistanceThreshold) {
      continue;
    }
    if (std::fabs(center_sl.l()) < min_lateral_distance) {
      min_lateral_distance = std::fabs(center_sl.l());
      *stop_line_s = center_sl.s();
      find_valid_stop_line = true;
    }
  }
  return find_valid_stop_line;
}

// 清空非 ETC 通道的驻停状态，为下一个收费站复位
void ResetNonEtcStopStatus(PlatoonTollGateStatus* const status) {
  status->clear_non_etc_stop_start_time();
  status->clear_non_etc_barrier_lowered_seen();
  status->clear_non_etc_barrier_raised_start_time();
  status->clear_non_etc_stop_finished();
  status->clear_non_etc_restop_offset();
}

// 车头已停稳在目标停车位置附近
bool HasStoppedAtTarget(const TollGateContext& context) {
  return context.ego_speed <= kStopSpeedThreshold &&
         std::fabs(context.ego_front_edge_s - context.target_stop_s()) <=
             kStopPositionTolerance;
}

}  // namespace

TollGateContext BuildTollGateContext(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    Frame* const frame, const pnc::ScenarioConfig& scenario_config) {
  TollGateContext context;
  const auto& config = scenario_config.platoon_toll_gate_scenario_config();

  const auto& command = PlatoonInstruction::Instance()->command();
  context.is_etc = command.platoon_toll_station_mode_set() ==
                   planning::PlatoonCommand::MODE_ETC;
  context.force_creep = command.toll_gate_control_req() ==
                        planning::PlatoonCommand::TOLL_GATE_CONTROL_CREEP;

  const pnc::TollGate& toll_gate_status = frame->GetTollGateStatus();
  // 只有杆可见且检测为落下才算落杆，杆不可见时按抬起处理
  context.barrier_lowered = toll_gate_status.barrier_arm_visible() == 1 &&
                            toll_gate_status.barrier_arm_raised() == 0;
  context.barrier_raised = !context.barrier_lowered;

  context.stop_line_offset = context.is_etc ? config.etc_stop_line_offset()
                                            : config.non_etc_stop_line_offset();
  context.ego_speed =
      reference_line_info->truck_state().tractor_state().linear_velocity();
  context.ego_front_edge_s = GetEgoFrontEdgeS(reference_line_info, frame);
  // 非 ETC 过了停止线、到收费杆前还可能重新停车，停止线要一直找得到
  const double keep_behind_s =
      context.is_etc ? context.stop_line_offset : kNonEtcBarrierZone;
  context.has_stop_line = FindNearestStopLine(
      reference_line_info, frame, context.ego_front_edge_s,
      std::fmax(kBackSearchDistance, keep_behind_s + kBackSearchBuffer),
      &context.stop_line_s);

  ADEBUG << "Toll gate context, is_etc: " << context.is_etc
         << ", barrier_lowered: " << context.barrier_lowered
         << ", barrier_raised: " << context.barrier_raised
         << ", force_creep: " << context.force_creep
         << ", ego_front_edge_s: " << context.ego_front_edge_s
         << ", has_stop_line: " << context.has_stop_line
         << ", stop_line_s: " << context.stop_line_s
         << ", stop_line_offset: " << context.stop_line_offset;
  return context;
}

int BuildStopDecisionAtStopLine(
    const TollGateContext& context, const std::string& stop_wall_id,
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  if (reference_line_info == nullptr || frame == nullptr) {
    AERROR << "Reference line info or frame is nullptr.";
    return -1;
  }
  // 找不到停止线时无法推算目标停车位置，不建停车墙
  if (!context.has_stop_line) {
    ADEBUG << "No valid toll gate stop line found, skip stop decision";
    return 0;
  }
  const auto& reference_line = reference_line_info->reference_line();
  const double stop_line_s = context.stop_line_s;
  if (stop_line_s < 0.0 || stop_line_s > reference_line.length()) {
    ADEBUG << "Stop line s [" << stop_line_s << "] is not on reference line";
    return 0;
  }

  // 停止墙直接建在目标停车位置（停止线 + 偏移），后续控制链路无需额外补偿
  const double wall_s = stop_line_s + context.stop_line_offset;
  const double stop_distance = -kVirtualStopWallBuffer;
  ADEBUG << "Create stop wall for toll gate, id: " << stop_wall_id
         << ", stop_line_s: " << stop_line_s
         << ", stop_line_offset: " << context.stop_line_offset
         << ", wall_s: " << wall_s
         << ", stop_distance: " << stop_distance;

  const auto* obstacle = frame->CreateStopObstacle(
      reference_line_info, stop_wall_id, wall_s, kStopWallLength,
      kStopWallWidth);
  if (!obstacle) {
    AERROR << "Failed to create obstacle [" << stop_wall_id << "]";
    return -1;
  }
  return planning::util::BuildStopDecision(obstacle, wall_s, stop_distance,
                                           reference_line_info);
}

bool UpdateTollGateStopDecision(TollGateContext* const context,
                                const pnc::ScenarioConfig& scenario_config,
                                PlatoonTollGateStatus* const status) {
  if (!context->is_etc && !context->force_creep) {
    // 杆被前车挡住看不见时按抬杆放行，放行后还没过收费杆又持续看到落杆：
    // 就近重新停车，等杆重新抬起。重新停车进行中不再重算停车位，否则停车位跟着车走
    const bool released =
        status->non_etc_stop_finished() ||
        (!status->has_non_etc_restop_offset() &&
         context->HasPassedStopTarget());
    const bool lowered_after_release = released && context->barrier_lowered &&
                                       context->BeforeBarrierZoneEnd();
    if (!lowered_after_release) {
      status->clear_non_etc_release_lowered_start_time();
    } else {
      const double now = pnc::Time::NowInSeconds();
      if (!status->has_non_etc_release_lowered_start_time()) {
        status->set_non_etc_release_lowered_start_time(now);
      }
      const double lowered_time =
          now - status->non_etc_release_lowered_start_time();
      ADEBUG << "Toll gate non-ETC: barrier lowered after release for "
             << lowered_time << " s";
      if (lowered_time >= kRestopLoweredConfirmTime) {
        const double brake_distance =
            std::fmax(kRestopMinDistance, context->ego_speed *
                                              context->ego_speed /
                                              (2.0 * kRestopDecel));
        ResetNonEtcStopStatus(status);
        status->clear_non_etc_release_lowered_start_time();
        status->set_non_etc_restop_offset(context->ego_front_edge_s +
                                          brake_distance -
                                          context->stop_line_s);
        AINFO << "Toll gate non-ETC: barrier lowered after release, restop at "
              << status->non_etc_restop_offset()
              << " m from stop line, ego_front - stop_line: "
              << context->ego_front_edge_s - context->stop_line_s
              << ", ego_speed: " << context->ego_speed
              << ", lowered_time: " << lowered_time;
      }
    }
    // 重新停车位比默认停车位靠前，沿用到本收费站复位
    if (status->has_non_etc_restop_offset()) {
      context->stop_line_offset = std::fmax(context->stop_line_offset,
                                            status->non_etc_restop_offset());
    }
  }

  // 头车强制放行，或车头已驶过目标停车位置，均放行并为下一个收费站复位
  if (context->force_creep || context->HasPassedStopTarget()) {
    ADEBUG << "Toll gate stop decision: pass, force_creep: "
           << context->force_creep
           << ", HasPassedStopTarget: " << context->HasPassedStopTarget();
    ResetNonEtcStopStatus(status);
    return false;
  }

  // ETC 通道只在收费杆落下时停车
  if (context->is_etc) {
    ResetNonEtcStopStatus(status);
    return context->barrier_lowered;
  }

  // 非 ETC 通道：本次收费站已驻停完成，放行
  if (status->non_etc_stop_finished()) {
    return false;
  }
  // 找不到停止线时无从确定停车位置
  if (!context->has_stop_line) {
    return false;
  }
  // 非 ETC 通道无论收费杆状态都要先停在停止线前，停稳后才开始计时
  if (!status->has_non_etc_stop_start_time()) {
    if (!HasStoppedAtTarget(*context)) {
      ADEBUG << "Toll gate non-ETC: approaching stop line, ego_speed: "
             << context->ego_speed
             << ", ego_front_edge_s: " << context->ego_front_edge_s
             << ", target_stop_s: " << context->target_stop_s();
      return true;
    }
    status->set_non_etc_stop_start_time(pnc::Time::NowInSeconds());
    AINFO << "Toll gate non-ETC: start waiting at s "
          << context->ego_front_edge_s;
  }

  // 驻停期间出现落杆即视为人工缴费，需等满人工缴费时间；落杆同时中断抬杆持续计时
  const double now = pnc::Time::NowInSeconds();
  if (context->barrier_lowered) {
    status->set_non_etc_barrier_lowered_seen(true);
    status->clear_non_etc_barrier_raised_start_time();
  } else if (!status->has_non_etc_barrier_raised_start_time()) {
    status->set_non_etc_barrier_raised_start_time(now);
  }

  // 放行需同时满足：驻停时长够 + 收费杆持续抬起时长够。重新停车已在停止线停过，
  // 只等杆重新抬起，不再等满人工缴费时间
  const auto& config = scenario_config.platoon_toll_gate_scenario_config();
  const double required_stop_duration =
      status->non_etc_barrier_lowered_seen() &&
              !status->has_non_etc_restop_offset()
          ? config.non_etc_min_stop_duration()
          : 0.0;
  const double stopped_time = now - status->non_etc_stop_start_time();
  const double barrier_raised_time =
      status->has_non_etc_barrier_raised_start_time()
          ? now - status->non_etc_barrier_raised_start_time()
          : 0.0;
  ADEBUG << "Toll gate non-ETC stopped_time: " << stopped_time << "/"
         << required_stop_duration
         << ", barrier_raised_time: " << barrier_raised_time << "/"
         << config.non_etc_confirm_stop_duration()
         << ", barrier_lowered_seen: "
         << status->non_etc_barrier_lowered_seen();
  if (stopped_time >= required_stop_duration &&
      status->has_non_etc_barrier_raised_start_time() &&
      barrier_raised_time >= config.non_etc_confirm_stop_duration()) {
    status->set_non_etc_stop_finished(true);
    AINFO << "Toll gate non-ETC: stop finished, stopped_time: " << stopped_time
          << ", barrier_raised_time: " << barrier_raised_time;
    return false;
  }
  return true;
}

double UpdateEtcPassCreepSpeed(const TollGateContext& context,
                               const pnc::ScenarioConfig& scenario_config,
                               PlatoonTollGateStatus* const status) {
  // 越过停止线后标志一直保持，直到抬杆或驶向下一个停止线时复位；
  // 停止线驶出搜索范围后无从判断，沿用上一帧结果
  if (!context.is_etc || context.barrier_raised) {
    status->set_etc_passed_stop_line(false);
  } else if (context.has_stop_line) {
    status->set_etc_passed_stop_line(context.HasPassedStopLine());
  }

  const auto& config = scenario_config.platoon_toll_gate_scenario_config();
  if (!status->etc_passed_stop_line()) {
    return config.target_creep_speed();
  }
  ADEBUG << "ETC lane, ego passed stop line, creep speed: "
         << config.etc_pass_creep_speed();
  return config.etc_pass_creep_speed();
}

}  // namespace toll_gate
}  // namespace planning
}  // namespace deepway
