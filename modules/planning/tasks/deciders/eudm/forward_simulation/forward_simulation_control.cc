/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// ForwardSimulation 的控制与限幅部分，从 forward_simulation.cc 拆分而来： PropagateOneStep（IDM/CACC/RearCACC 纵向 + PurePursuit
// 横向的单步推进， ego 与社会车辆共用）以及 ApplyCutInAdaptation、LimitLongitudinalControlEgo/Social、 SteerAngleRateLimit（含 kSteerRate
// 查表）、LimitLateralControl、 LimitLateralControlNoRate、ComputeLcObstacleAvoidanceSteerAndAcc、
// SetEgoSimulationParams。 成员函数声明仍全部保留在 forward_simulation.h；
// 本文件与主文件共享的 static 成员（pedestrian_ahead_、braking_comfort_、
// cut_in_active_、last_leading_s_、wheel_base_ 等）的定义保留在 forward_simulation.cc，这里通过头文件声明直接访问，行为与拆分前一致。
// kSteerRate 三张表原为主文件命名空间级 constexpr（内部链接），只被 SteerAngleRateLimit 使用，随函数一起搬入本文件。

#include "tasks/deciders/eudm/forward_simulation/forward_simulation.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "common/logger/logger.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/time/time.h"
#include "common/math/box2d.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/util/truck_helper.h"
#include "common/util/coordinate.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/controller/idm.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/controller/pure_pursuit.h"
#include "tasks/deciders/eudm/controller/cacc.h"
#include "tasks/deciders/eudm/controller/vehicle_model.h"
#include "platoon/lead_vehicle.h"
#include "platoon/platoon_instruction.h"

namespace deepway {
namespace planning {
// 方向盘转速上限随车速变化：低速放开，高速维持 truck_config 里的 200 deg/s。 表内线性插值，表外取端点值。
constexpr double kSteerRateSpeed[] = {2.0, 5.0, 10.0, 15.0};  // m/s
constexpr double kSteerRateAtWheel[] = {900.0, 600.0, 300.0, 200.0};  // deg/s
constexpr int kSteerRateSize = 4;

void ForwardSimulation::SetEgoSimulationParams(EudmScenario* const scenario, const DcpAction& action,
                                               IdmConfigs* const idm_params, PurePursuitConfigs* const pp_params) {
  if (action.lon_action() == EudmLonAction::MODERATE) {
    *idm_params = config_.moderate_idm_params();
    idm_params->set_desired_velocity(scenario->desired_speed());
  } else if (action.lon_action() == EudmLonAction::AGGRESSIVE) {
    *idm_params = config_.aggressive_idm_params();
    idm_params->set_desired_velocity(scenario->desired_speed() * 1.1);
  } else if (action.lon_action() == EudmLonAction::CONSERVATIVE) {
    *idm_params = config_.conservative_idm_params();
    idm_params->set_desired_velocity(scenario->desired_speed() * 0.9);
  } else if (action.lon_action() == EudmLonAction::BORROW) {
    // BORROW（借道）队列期望速度固定 2 m/s。
    *idm_params = config_.conservative_idm_params();
    idm_params->set_desired_velocity(2.0);
  }
  *pp_params = config_.pp_params();
}

bool ForwardSimulation::PropagateOneStep(double sim_dt, IdmConfigs& idm_params, const PurePursuitConfigs& pp_params,
                                         double wheel_base, const State& init_state,
                                         const std::vector<pnc::PathPoint>& target_path,
                                         const LonState& leading_state, Control* const last_control,
                                         State* const next_state, bool use_cacc, double lat_track_offset,
                                         const std::string& leading_id, double perception_acc,
                                         bool is_rear, bool is_cacc_forward,
                                         bool use_path_theta, bool platoon_only,
                                         const std::string& lc_avoid_target_id,
                                         const std::pair<std::string, LonState>* const second_leading,
                                         const std::pair<std::string, LonState>* const gap_front_on_lead_line,
                                         const double speed_cap) {
  double desired_acc = 0.0;
  // Cache ego speed to avoid repeated Eigen element access.
  const double v = init_state(3);
  // Cut-in detection and parameter adaptation. Only the ego (use_cacc) feeds the shared cross-frame cut-in state;
  // obstacles pass an empty id so their simulations do not pollute the ego's cut-in tracking.
  double min_jerk = 0.0, min_acc = 0.0, thw_factor = 1.0, safe_dist_factor = 1.0;
  ApplyCutInAdaptation(sim_dt, leading_state, init_state, &thw_factor, &safe_dist_factor, &min_jerk, &min_acc,
                       use_cacc ? leading_id : std::string(""));

  auto compute_idm_acc = [&](const LonState& ls) {
    IntelligentDriverModel idm;
    IDMParameters idm_params_struct{
        idm_params.desired_velocity(),  idm_params.desired_time_headway(),
        idm_params.max_acceleration(),  idm_params.comfortable_deceleration(),
        idm_params.min_safe_distance(), idm_params.acceleration_exponent()};
    idm.Init(idm_params_struct);
    double ff_acc = ls(2) < 0.0 ? ls(2) : 0.0;
    double acc = idm.ComputeAcceleration(init_state(3), ls(1), ls(0), ff_acc);

    return acc;
  };

  if (use_cacc) {
    CACCController cacc;
    CACCParameters cacc_params;
    cacc_params.desired_velocity = std::min(idm_params.desired_velocity(), leading_state(1));
    cacc_params.desired_time_gap = 1.2;
    cacc_params.min_safe_distance = idm_params.min_safe_distance();
    // 虚拟前车时增强参数响应
    if (leading_id.rfind("vobs_", 0) == 0) {
      if (v > leading_state(1)) { cacc_params.kV += 0.1; }  // 自车比前车快时增强速度差增益
      double vobs_safe_dist = PlatoonInstruction::Instance()->command().min_safe_following_distance() * safe_dist_factor;
      double vobs_thw = cacc_params.desired_time_gap * thw_factor;
      double vobs_s_desired = vobs_safe_dist + std::fmax(0.0, v * vobs_thw);
      if (leading_state(0) < vobs_s_desired) { cacc_params.kP += 0.1; }  // 自车小于安全距离时增强位置增益
    }
    // 社会车切入（L4-46052）：前车不是领航车、比自车快、且已贴近到编队安全距离以内时，不追着切入车往前贴 ——
    // 期望速度按速度误差收窄（误差 < 1.0 时完全跟随自车当前速度，> 1.0 时只留 1.0 的追赶余量），kV 保持名义值。
    const auto platoon_lead_obs = LeadVehicle::Instance()->obstacle_ptr();
    const bool primary_is_platoon_lead = platoon_lead_obs != nullptr && leading_id == platoon_lead_obs->id();
    const bool cut_in_gap_lower_ref =
        cut_in_active_ && platoon_lead_obs != nullptr && !leading_id.empty() && !primary_is_platoon_lead &&
        v > 1.0 && leading_state(1) > v && leading_state(0) > 0.0 &&
        leading_state(0) < PlatoonInstruction::Instance()->command().min_safe_following_distance();
    if (cut_in_gap_lower_ref) {
      // 速度误差 < 1.0 时期望速度就取自车当前速度（不追）；> 1.0 时只留 1.0 的追赶余量。
      const double speed_error = leading_state(1) - v;  // > 0 by the condition above
      cacc_params.desired_velocity =
          std::min(cacc_params.desired_velocity, leading_state(1) - std::min(1.0, speed_error));
    }
    // 前车比自车慢且间距落进 (0, min_safe_following_distance)：位置增益按贴近程度线性加到最多 +0.2，
    // 让"自车还在往前贴"的这段更早压下来（L4-46052）。与上面的切入削弱按速度方向互斥；
    // 领航车不走这条（编队跟车另有 3 m 内的 P 兜底），避免与编队间距策略打架。
    const double slow_lead_kp_far =
        PlatoonInstruction::Instance()->command().min_safe_following_distance();
    double slow_lead_kp_add = 0.0;
    if (!primary_is_platoon_lead && leading_state(1) < v && leading_state(0) > 0.0 &&
        slow_lead_kp_far > 1.0) {
      const double lead_gap = leading_state(0);
      if (lead_gap <= 1.0) {
        slow_lead_kp_add = 0.2;
      } else if (lead_gap < slow_lead_kp_far) {
        slow_lead_kp_add = 0.2 * (slow_lead_kp_far - lead_gap) / (slow_lead_kp_far - 1.0);
      }
    }
    // 斜坡只作用在主目标这条 CACC 上：次近车 / 间隙前方通道算的是另一台车的 gap，必须沿用名义增益，
    // 所以 Init 之后把增量撤掉，后面拷贝出去的 second/gf 参数拿到的仍是基准 kP。
    const double primary_kp = cacc_params.kP + slow_lead_kp_add;
    cacc_params.kP = primary_kp;
    cacc.Init(cacc_params);
    cacc_params.kP -= slow_lead_kp_add;
    double thw = 0;
    double safe_distance = 0;
    if (!leading_id.empty() && leading_id != LeadVehicle::Instance()->obstacle_ptr()->id()) {
      thw = cacc_params.desired_time_gap * thw_factor;
    } else { thw = PlatoonInstruction::Instance()->command().time_headway() * thw_factor; }
    safe_distance = PlatoonInstruction::Instance()->command().min_safe_following_distance() * safe_dist_factor;
    double s_desired = safe_distance + std::fmax(0.0, v * thw);
    // 前方有行人时额外增加 1.5m 期望跟车距离，保证安全余量
    if (pedestrian_ahead_) {
      s_desired += 1.5;
      // 若实际跟车间距小于期望间距，强化 CACC 位置误差增益，使跟车响应更积极
      if (leading_state(0) < s_desired) { cacc_params.kP = 0.25; }
    }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] EGO_CACC_IN id=" << leading_id << " lead(gap,v,a)=" << leading_state(0)
            << "," << leading_state(1) << "," << leading_state(2) << " s_desired=" << s_desired << " ego_v=" << v
            << " v_desired=" << cacc_params.desired_velocity << " kp=" << primary_kp
            << (cut_in_gap_lower_ref ? " cut_in_lower_ref=1" : "")
            << (slow_lead_kp_add > 0.0 ? " slow_lead_kp=1" : "");
    }
    desired_acc = cacc.ComputeAcceleration(v, leading_state(1), 0.0,
        leading_state(0), s_desired, leading_state(2), cacc_params.desired_velocity);
    // 第二近前车候选：用同一套 CACC 参数再算一次纵向加速度，与主目标的取 min（更保守）。
    // 期望时距与主目标同口径区分“是否领航车”：次近=领航车→编队 command 时距；普通社会车→通用 desired_time_gap。
    // 激活门槛：次近速度低于主目标速度，或次近是领航车（主目标跟的是社会车时，编队间距约束仍需对领航车生效）。
    const std::string platoon_lead_id = (LeadVehicle::Instance()->obstacle_ptr() != nullptr)
        ? LeadVehicle::Instance()->obstacle_ptr()->id() : std::string();
    const bool second_is_lead = second_leading != nullptr && !second_leading->first.empty() &&
                                second_leading->first == platoon_lead_id;
    // 主目标是否是领航车：次近通道的参数选择与下面的领航车贴边兜底共用。
    const bool primary_is_lead = !leading_id.empty() && leading_id == platoon_lead_id;
    if (second_leading != nullptr && !second_leading->first.empty() &&
        second_leading->first != leading_id &&
        (second_leading->second(1) < leading_state(1) || second_is_lead)) {
      const LonState& second_state = second_leading->second;
      CACCParameters second_cacc_params = cacc_params;
      second_cacc_params.desired_velocity = std::min(idm_params.desired_velocity(), second_state(1));
      // 主目标是领航车、次近是社车：放宽次近 CACC 的位置误差下限（-15 -> -30 m），让远处的次近社车不
      // 拖住取 min 后的自车收间隙/跟领航请求。
      if (!second_is_lead && primary_is_lead) {
        second_cacc_params.s_error_lower_bound = -30.0;
      }
      CACCController cacc_second;
      cacc_second.Init(second_cacc_params);
      // 次近不叠加主目标加塞自适应因子（thw_factor / safe_dist_factor），用裸参数。
      double second_thw = second_is_lead
          ? PlatoonInstruction::Instance()->command().time_headway()
          : second_cacc_params.desired_time_gap;
      double second_s_desired = PlatoonInstruction::Instance()->command().min_safe_following_distance()
          + std::fmax(0.0, v * second_thw);
      double second_acc = cacc_second.ComputeAcceleration(v, second_state(1), 0.0,
          second_state(0), second_s_desired, second_state(2), second_cacc_params.desired_velocity);
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] EGO_CACC_SECOND id=" << second_leading->first
              << " is_lead=" << second_is_lead
              << " lead(gap,v,a)=" << second_state(0) << "," << second_state(1) << "," << second_state(2)
              << " thw=" << second_thw << " s_desired=" << second_s_desired << " ego_v=" << v
              << " second_acc=" << second_acc << " primary_acc=" << desired_acc;
      }
      // 次近为锥桶且主目标是领航车时不做取 min：锥桶多是领航刚绕开的施工/占道目标，不应压过编队跟车
      // 的纵向控制（与主目标查找里"贴线时锥桶不当前车"的口径一致）。
      const bool second_is_cone = [&]() {
        for (const auto& kv : obstacle_groups_) {
          for (const auto& o : kv.second) {
            if (o.obst_id == second_leading->first) {
              return o.sub_type == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
                     o.sub_type == pnc::PerceptionObstacle::ST_OTHER_CONE;
            }
          }
        }
        return false;
      }();
      // Waiting for a gap tracks the ego lane (offset != 0), so its cones lie on
      // the ego path and must still brake the ego (L4-45109)
      const bool on_lead_line = std::fabs(lat_track_offset) < 1e-6;
      if (second_is_cone && primary_is_lead && on_lead_line) {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] EGO_CACC_SECOND skip cone_vs_lead second=" << second_leading->first
                << " primary=" << leading_id << " second_acc=" << second_acc << " primary_acc=" << desired_acc;
        }
      } else {
        desired_acc = std::min(desired_acc, second_acc);
      }
    }
    // gap front 为社会车时（上游按领航目标车道线算好其“前车态”）：用编队 thw/安全距离口径再解一条 CACC
    // 减速度，与当前结果取 min —— 编队在领航车道走廊内纵向不越过该社会车。
    if (gap_front_on_lead_line != nullptr && !gap_front_on_lead_line->first.empty()) {
      const LonState& gf_state = gap_front_on_lead_line->second;
      CACCParameters gf_cacc_params = cacc_params;
      gf_cacc_params.desired_velocity = std::min(idm_params.desired_velocity(), gf_state(1));
      CACCController cacc_gf;
      cacc_gf.Init(gf_cacc_params);
      const double gf_thw = PlatoonInstruction::Instance()->command().time_headway();
      const double gf_safe = PlatoonInstruction::Instance()->command().min_safe_following_distance();
      const double gf_s_desired = gf_safe + std::fmax(0.0, v * gf_thw);
      const double gf_acc = cacc_gf.ComputeAcceleration(v, gf_state(1), 0.0, gf_state(0), gf_s_desired,
                                                        gf_state(2), gf_cacc_params.desired_velocity);
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] EGO_CACC_GAP_FRONT id=" << gap_front_on_lead_line->first
              << " leadline(s,v,a)=" << gf_state(0) << "," << gf_state(1) << "," << gf_state(2)
              << " s_desired=" << gf_s_desired << " gf_acc=" << gf_acc << " primary_acc=" << desired_acc;
      }
      desired_acc = std::min(desired_acc, gf_acc);
    }
    // The curve speed limit only enters the CACC velocity term, so catching up a
    // large gap kept accelerating past it (L4-47992); then only ease back down.
    // Far gap as in the CACC gap blend start; close following is left as is
    constexpr double kFarGapRatio = 1.5;
    const double v_cap = std::max(speed_cap, idm_params.desired_velocity());
    if (v > v_cap && leading_state(0) > kFarGapRatio * s_desired) {
      const double cap_acc = cacc_params.kV * (v_cap - v);
      if (FLAGS_enable_eudm_debug_print && desired_acc > cap_acc) {
        AINFO << "[EUDM/ForwardSim] EGO_SPEED_CAP v=" << v << " cap=" << v_cap << " acc=" << desired_acc
              << " -> " << cap_acc;
      }
      desired_acc = std::min(desired_acc, cap_acc);
    }
    // Anti-second-start
    if (leading_state(1) < 0.1 && leading_state(2) < 0.0001 && leading_state(0) <= safe_distance) {
      desired_acc = std::min(desired_acc, 0.0);
    }
    //Optimize follow-to-stop braking comfort
    if (v < 1 && leading_state(1) <= 0.01 && leading_state(2) <= 0.001 && desired_acc < 0.0 && !pedestrian_ahead_)
    {
      if (leading_state(0) > 4.0 || braking_comfort_) {
        braking_comfort_ = true;
        if (- v * v * 0.5 > desired_acc) { desired_acc = std::min((desired_acc - v * v * 0.5) * 0.5 , - v * v * 0.5); }
        desired_acc = std::min(desired_acc, -0.15);
        if (FLAGS_enable_eudm_debug_print) { 
          AINFO << "follow-to-stop braking comfort=" << desired_acc << " " << - v * v * 0.5;
        }
      }
      if (v <= 0.0) { braking_comfort_ = false; }
    } else { braking_comfort_ = false; }
    // 若 pedestrian_ahead_ 置位（该 future 前方有行人），禁止加速
    if (pedestrian_ahead_ && desired_acc > 0.0) { desired_acc = 0.0; }
    // 领航车跟得过近（纵向距离 < 3 m）时，用只含位置项的 P 控制器兜底减速，避免编队间距被持续压缩。
    // kp 随间距插值：3 m 处 0.3，1 m 处 0.4（越近越狠），1 m 以内维持 0.4。
    const LonState* platoon_lead_state = nullptr;
    double platoon_lead_s_desired = 0.0;
    if (primary_is_lead) {
      platoon_lead_state = &leading_state;
      platoon_lead_s_desired = s_desired;
    } else if (second_is_lead) {
      platoon_lead_state = &second_leading->second;
      // 与次近通道同口径：编队时距 + 编队最小安全距离，不叠加加塞自适应因子。
      platoon_lead_s_desired = PlatoonInstruction::Instance()->command().min_safe_following_distance() +
                               std::fmax(0.0, v * PlatoonInstruction::Instance()->command().time_headway());
    }
    if (platoon_lead_state != nullptr && (*platoon_lead_state)(0) < 3.0) {
      constexpr double kFarGap = 3.0;   // kp = 0.3
      constexpr double kNearGap = 1.0;  // kp = 0.4
      const double lead_gap = (*platoon_lead_state)(0);
      const double closeness =
          std::min(std::max((kFarGap - lead_gap) / (kFarGap - kNearGap), 0.0), 1.0);
      const double kp = 0.3 + 0.1 * closeness;
      const double p_acc = kp * (lead_gap - platoon_lead_s_desired);
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] LEAD_GAP_FALLBACK src=" << (primary_is_lead ? "primary" : "second")
              << " id=" << (primary_is_lead ? leading_id : second_leading->first) << " gap=" << lead_gap
              << " s_desired=" << platoon_lead_s_desired << " kp=" << kp << " p_acc=" << p_acc
              << " acc_before=" << desired_acc;
      }
      desired_acc = std::min(desired_acc, p_acc);
    }
  } else if (is_rear) {
    CACCController cacc;
    CACCParameters cacc_params;
    cacc_params.desired_velocity = leading_state(1);
    cacc.Init(cacc_params);
    double s_desired;
    if (leading_id != "ego" && v > leading_state(1)) {
      // obs 前车不是自车且 obs 比前车快，期望距离 = 当前距离
      s_desired = leading_state(0);
    } else if (leading_id == "ego") {
      // 否则期望距离 = 当前距离 + v * 0.5
      s_desired = leading_state(0) + v * 0.5;
    } else { s_desired = leading_state(0); }
    desired_acc = cacc.ComputeAcceleration(v, leading_state(1), 0.0, leading_state(0), s_desired, leading_state(2),
        cacc_params.desired_velocity);
    // CaccForward 用于社会车辆：若 CACC 计算出的期望加速度 > 0，则根据 obs 自身感知加速度限制，避免不合理加速。
    if (desired_acc > 0.0) {
      if (perception_acc < 0.0) {
        desired_acc = 0.0;
      } else {
        desired_acc = std::min(desired_acc, perception_acc);
      }
    }
  } else if (is_cacc_forward) {
    CACCController cacc;
    CACCParameters cacc_params;
    cacc_params.desired_velocity = leading_state(1);
    cacc.Init(cacc_params);
    double s_desired;
    s_desired = leading_state(0);
    desired_acc = cacc.ComputeAcceleration(v, leading_state(1), 0.0, leading_state(0), s_desired, leading_state(2),
        cacc_params.desired_velocity);
    // CaccForward 用于社会车辆：若 CACC 计算出的期望加速度 > 0，则根据 obs 自身感知加速度限制，避免不合理加速。
    if (desired_acc > 0.0) {
      if (perception_acc < 0.0) {
        desired_acc = 0.0;
      } else { desired_acc = std::min(desired_acc, perception_acc); }
    }
    } else {
    desired_acc = compute_idm_acc(leading_state);
  }

  // TODO: if an obstacle is initially static, set desired_acc is zero

  PurePursuitController pure_pursuit;
  pure_pursuit.Init(wheel_base, pp_params.lookahead_dist_ratio(), pp_params.min_lookahead_dist(), use_path_theta);
  double steer_angle = 0.0;
  pure_pursuit.ComputeControlCommandWithShift(target_path, init_state, lat_track_offset, &steer_angle);
  // Lane-change obstacle avoidance: override the steer angle with a more conservative value when a social vehicle
  // is dangerously close on the lane-change side.
  // Lane-change obstacle avoidance: only when the DCP tree has at most 2 action sequences and the current lateral
  // action is PLATOON_FOLLOWING. Uses the flag set in EgoAgentForwardSimOneStep.
  if (platoon_only) {
    steer_angle = ComputeLcObstacleAvoidanceSteerAndAcc(init_state, steer_angle, wheel_base, 
                                                        pp_params, &desired_acc, lc_avoid_target_id);
  }
  if (use_cacc) {
    LimitLateralControl(sim_dt, v, (*last_control)(1), &steer_angle);
  } else { LimitLateralControlNoRate(sim_dt, v, (*last_control)(1), &steer_angle); }
  if (is_rear && leading_id == "ego") { min_jerk *= 0.8; min_acc *= 0.8; }

  if (use_cacc) {
    constexpr double kTargetSpeedMargin = 1e-3;  // m/s，保证严格小于
    // 编队限速引起的减速幅值上限 (m/s²)：acc_cap 是"一步降到 target_speed"所需的加
    // 速度，自车明显快于 target_speed 时它是很强的减速，需先削顶再与 desired_acc 比较；
    // 若先覆盖 desired_acc 再削顶，会把 CACC/IDM 自己算出的更强刹车需求抬回 -1。
    constexpr double kTargetSpeedMaxDecel = -1.0;
    const double target_speed =
        PlatoonInstruction::Instance()->command().target_speed();
    if (target_speed > 0.0) {
      double acc_cap = (target_speed - kTargetSpeedMargin - v) / sim_dt;
      if (v > target_speed) {
        acc_cap = std::max(acc_cap, kTargetSpeedMaxDecel);
      }
      if (desired_acc > acc_cap) {
        desired_acc = acc_cap;
      }
    }
  }

  if (use_cacc) {
    LimitLongitudinalControlEgo(sim_dt, v, steer_angle, wheel_base, (*last_control)(0), &desired_acc, min_jerk, min_acc);
  } else {
    LimitLongitudinalControlSocial(sim_dt, v, steer_angle, wheel_base, (*last_control)(0), &desired_acc, min_jerk, min_acc);
  }

  Control control_vector(desired_acc, steer_angle);
  VehicleModel vehicle_model;
  vehicle_model.Init(wheel_base);
  *next_state = vehicle_model.UpdateState(init_state, control_vector, sim_dt);

  *last_control= control_vector;
  return true;
}

// 借道专用的一步前向传播，基于 PropagateOneStep 的自车（use_cacc）分支：
// CACC 纵向跟车（行人限速，不做 cut-in 自适应），PurePursuit 横向跟随借道
// 路径（use_path_theta），无 gap 横向偏移、无 platoon_only 变道避让、
// 无虚拟前车。仅在 EgoAgentForwardSimForBorrow 中调用。
bool ForwardSimulation::PropagateOneStepForBorrow(double sim_dt, IdmConfigs& idm_params,
                                                  const PurePursuitConfigs& pp_params, double wheel_base,
                                                  const State& init_state, const std::vector<pnc::PathPoint>& target_path,
                                                  const LonState& leading_state, Control* const last_control,
                                                  State* const next_state, const std::string& leading_id,
                                                  bool yield_to_side_obs) {
  double desired_acc = 0.0;
  const double v = init_state(3);
  const double min_jerk = FLAGS_comfortable_longitudinal_jerk_lower_bound;
  const double min_acc = FLAGS_comfortable_longitudinal_acceleration_lower_bound;

  CACCController cacc;
  CACCParameters cacc_params;
  cacc_params.desired_velocity =
      std::min(idm_params.desired_velocity(), leading_state(1));
  cacc_params.desired_time_gap = 1.0;
  cacc_params.min_safe_distance = idm_params.min_safe_distance();
  cacc.Init(cacc_params);
  double thw = 0;
  double safe_distance = 0;
  if (!leading_id.empty() &&
      leading_id != LeadVehicle::Instance()->obstacle_ptr()->id()) {
    thw = cacc_params.desired_time_gap;
  } else {
    thw = PlatoonInstruction::Instance()->command().time_headway();
  }
  safe_distance =
      PlatoonInstruction::Instance()->command().min_safe_following_distance();
  double s_desired = safe_distance + std::fmax(0.0, v * thw);
  if (pedestrian_ahead_) {
    s_desired += 1.5;
    if (leading_state(0) < s_desired) {
      cacc_params.kP = 0.25;
    }
  }
  desired_acc = cacc.ComputeAcceleration(
      v, leading_state(1), 0.0, leading_state(0), s_desired, leading_state(2),
      cacc_params.desired_velocity);
  // Anti-second-start
  if (leading_state(1) < 0.1 && leading_state(2) < 0.0001 &&
      leading_state(0) <= safe_distance) {
    desired_acc = std::min(desired_acc, 0.0);
  }
  // follow-to-stop braking comfort
  if (v < 1 && leading_state(1) <= 0.01 && leading_state(2) <= 0.001 &&
      desired_acc < 0.0 && !pedestrian_ahead_) {
    if (leading_state(0) > 4.0 || braking_comfort_) {
      braking_comfort_ = true;
      if (-v * v * 0.5 > desired_acc) {
        desired_acc = std::min((desired_acc - v * v * 0.5) * 0.5,
                               -v * v * 0.5);
      }
      desired_acc = std::min(desired_acc, -0.15);
    }
    if (v <= 0.0) {
      braking_comfort_ = false;
    }
  } else {
    braking_comfort_ = false;
  }
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] BorrowCACC: thw=" << thw
          << " safe_distance=" << safe_distance
          << " leading_s=" << leading_state(0)
          << " leading_v=" << leading_state(1)
          << " leading_a=" << leading_state(2)
          << " desired_vel=" << cacc_params.desired_velocity
          << " desired_acc=" << desired_acc;
  }
  if (pedestrian_ahead_ && desired_acc > 0.0) {
    desired_acc = 0.0;
  }

  PurePursuitController pure_pursuit;
  pure_pursuit.Init(wheel_base, pp_params.lookahead_dist_ratio(),
                    pp_params.min_lookahead_dist(), /*use_path_theta=*/true);
  double steer_angle = 0.0;
  pure_pursuit.ComputeControlCommandWithShift(
      target_path, init_state, /*lat_track_offset=*/0.0, &steer_angle);
  LimitLateralControl(sim_dt, v, (*last_control)(1), &steer_angle);
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] PropagateOneStepForBorrow: limited_steer_angle="
          << steer_angle;
  }
  // 借道专用限幅：jerk/加速度基础限幅之外，再按方向盘转角→曲率限速的
  // 保守上限（表定 + 横向加速度模型，取更保守者）压 desired_acc，并受
  // 直线限速 idm_params.desired_velocity() 约束；超曲率限速时强制以
  // 舒适减速度收敛（见 LimitLongitudinalControlForBorrow）。
  // borrow 道侧向有来车：忽略 CACC 输出，直接取加速度下限尽可能减速
  // （随后仍经 LimitLongitudinalControlForBorrow 的 jerk 限制，减速连续）。
  if (yield_to_side_obs) {
    desired_acc = min_acc;
  }
  const double v_limit = idm_params.desired_velocity();
  LimitLongitudinalControlForBorrow(sim_dt, v, steer_angle, wheel_base,
                                    (*last_control)(0), &desired_acc,
                                    min_jerk, min_acc, v_limit);
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] PropagateOneStepForBorrow: final desired_acc="
          << desired_acc << " v_limit=" << v_limit;
  }

  Control control_vector(desired_acc, steer_angle);
  VehicleModel vehicle_model;
  vehicle_model.Init(wheel_base);
  *next_state = vehicle_model.UpdateState(init_state, control_vector, sim_dt);

  *last_control = control_vector;
  return true;
}


void ForwardSimulation::ApplyCutInAdaptation(double sim_dt, const LonState& leading_state, const State& init_state,
                                             double *thw_factor, double *safe_dist_factor, double* min_jerk,
                                             double* min_acc, const std::string& leading_id) {
  constexpr double kCutInThreshold = 3.0;  // m, sudden drop threshold
  constexpr double kCutInRecoveryTime = 3.6;  // s, linear recovery
  constexpr double kCutInThwFactor = 0.5;  // time-headway multiplier (reduce)
  constexpr double kCutInSafeDistFactor = 0.5;  // safe-distance multiplier (reduce)
  constexpr double kJerkRelaxFactor = 0.5;  // min_jerk relax factor
  constexpr double kAccRelaxFactor = 0.7;  // min_acc relax factor
  *thw_factor = 1.0;
  *safe_dist_factor = 1.0;
  // Compute min_jerk / min_acc with relaxation and recovery. Default: use the flag values.
  *min_jerk = FLAGS_longitudinal_jerk_lower_bound;
  *min_acc = FLAGS_longitudinal_acceleration_lower_bound;

  // A virtual obstacle (id prefixed with "vobs_") is not a real leading vehicle: it must not take part in the
  // cut-in judgement nor be stored into the cross-frame cut-in memory.
  const bool is_virtual_obstacle = leading_id.rfind("vobs_", 0) == 0;
  const std::string cut_in_leading_id = is_virtual_obstacle ? std::string() : leading_id;

  // Detect cut-in: leading vehicle distance drops by more than 5 m, or the leading vehicle id changes (a different
  // vehicle became the leader, e.g. a car merged into the lane ahead of ego).
  const bool leading_id_changed = !cut_in_active_ &&
      !cut_in_leading_id.empty() && !last_leading_id_.empty() &&
      cut_in_leading_id != last_leading_id_;
  if ((leading_state(0) < 1e5 && last_leading_s_ < 1e5 && last_leading_s_ - leading_state(0) > kCutInThreshold) && 
      leading_id_changed) {
    cut_in_active_ = true;
    cut_in_duration_ = 0.0;
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] ApplyCutInAdaptation: cut-in detected, " << "last_leading_s=" << last_leading_s_
            << " leading_s=" << leading_state(0) << " id_changed=" << leading_id_changed << " last_leading_id="
            << last_leading_id_ << " leading_id=" << leading_id;
    }
  }

  if (cut_in_active_ && !cut_in_leading_id.empty() && !last_leading_id_.empty() && 
      leading_id != last_leading_id_ && last_leading_s_ - leading_state(0) < 0.0) {
        cut_in_active_ = false;
        leading_vehicle_faster_ = false;
        cut_in_duration_ = 0.0;
  }

  // The virtual obstacle's distance / id are not stored, so that the cut-in memory only ever reflects real leading
  // vehicles.
  if (!is_virtual_obstacle) {
    last_leading_s_ = leading_state(0);
    if (!cut_in_leading_id.empty()) {
      last_leading_id_ = cut_in_leading_id;
    }
  }

  // If no leading vehicle, reset cut-in state
  if (leading_state(0) >= 1e5) {
    last_leading_s_ = std::numeric_limits<double>::max();
    last_leading_id_.clear();
    cut_in_active_ = false;
    cut_in_duration_ = 0.0;
    leading_vehicle_faster_ = false;
  }

  // Always compute speed comparison for LimitLongitudinalControlEgo/Social usage
  double lead_speed = leading_state(1);
  double platoon_speed = std::numeric_limits<double>::max();
  if (LeadVehicle::Instance()->is_valided()) { platoon_speed = LeadVehicle::Instance()->speed(); }
  double safe_distance = PlatoonInstruction::Instance()->command().min_safe_following_distance();
  const double min_lead_speed = std::min(lead_speed, platoon_speed);
  const double ego_speed = init_state(3);
  constexpr double kSpeedTolerance = 0.15;  // m/s, treat as "faster" if within tolerance

  // Apply cut-in parameter adaptation
  if (cut_in_active_) {
    cut_in_duration_ += sim_dt;
    // Relax min_jerk / min_acc to allow smoother deceleration behind a faster vehicle.
    // During cut-in, linearly recover from the relaxed values back to nominal over kCutInRecoveryTime.
    const double recovery = std::min(cut_in_duration_ / kCutInRecoveryTime, 1.0);
    const double jerk_factor = 1.0 + (kJerkRelaxFactor - 1.0) * (1.0 - recovery);
    const double acc_factor = 1.0 + (kAccRelaxFactor - 1.0) * (1.0 - recovery);

    double min_dec = acc_factor * FLAGS_longitudinal_acceleration_lower_bound;
    /// finalGap = S0 - (v1²/(2|a1|) - v2²/(2|a2|)) > safe_distance means safe
    double dec_finalGap = leading_state(0) - (ego_speed * ego_speed / 2 / std::fabs(min_dec)
                          - lead_speed * lead_speed / 2 / std::fabs(leading_state(2)));
    double teq = (ego_speed - lead_speed) / (leading_state(2) - min_dec);
    double acc_finalGap = leading_state(0) - (ego_speed * teq + 0.5 * FLAGS_longitudinal_acceleration_lower_bound * teq * teq
                          - lead_speed* teq + leading_state(2) * teq * teq / 2);

    if ((leading_state(2) < 0.0 && dec_finalGap > safe_distance) || 
        (leading_state(2) > 0.0 && acc_finalGap > safe_distance)) {
      leading_vehicle_faster_ = true;
    } else { leading_vehicle_faster_ = false; }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] ApplyCutInAdaptation: leading_vehicle_faster_, " << leading_vehicle_faster_
            << " dec_finalGap=" << dec_finalGap << " teq=" << teq << " acc_finalGap=" << acc_finalGap
            << " min_dec=" << min_dec << " ego_speed=" << ego_speed << " lead_speed=" << lead_speed
            << " lead_dec=" << leading_state(2);
    }
    if (leading_vehicle_faster_) {
      *min_jerk *= jerk_factor;
      *min_acc *= acc_factor;
    } else {
      *min_jerk = FLAGS_longitudinal_jerk_lower_bound;
      *min_acc = FLAGS_longitudinal_acceleration_lower_bound;
    }

    if (leading_vehicle_faster_) {
      // Linear recovery: factor goes from kCutInXxxFactor to 1.0
      const double recovery = std::min(cut_in_duration_ / kCutInRecoveryTime, 1.0);
      *thw_factor = 1.0 + (kCutInThwFactor - 1.0) * (1.0 - recovery);
      double current_thw = (leading_state(0) - safe_distance) / ego_speed;
      if (current_thw > *thw_factor) {
        if (current_thw > 1.0) {
          *thw_factor = 1.0;
        } else {
          *thw_factor = current_thw;
        }
      }
      if (leading_state(0) < 1.0) { *thw_factor = std::max(*thw_factor, 0.9); }
      *safe_dist_factor = 1.0;
    } else {
      *thw_factor = 1.0;
      *safe_dist_factor = 1.0;
    }

    // Reset cut-in flag after recovery
    if (cut_in_duration_ >= kCutInRecoveryTime) {
      cut_in_active_ = false;
      cut_in_duration_ = 0.0;
      *thw_factor = 1.0;
      *safe_dist_factor = 1.0;
    }
  }
}

// 自车纵向限幅：加速上限取动力性表实时值 GetMaxAcceleration()。
void ForwardSimulation::LimitLongitudinalControlEgo(double dt, double velocity, double steer_angle, double wheel_base,
                                                 double last_acc, double* const desired_acc, double min_jerk,
                                                 double min_acc) {
  // 静止目标被排除(变道脱出)时禁止加速:max_acc 置 0,速度只降不升。
  // 静止目标被排除(变道脱出)时:车速 <1m/s 允许起步加速,>=1m/s 后加速上限置 0(滑行,只降不升)。
  const double max_acc = (merge_away_excluded_ && velocity >= 1.0) ? 0.02
                                                                   : pnc::TruckStateProvider::GetMaxAccelerationCapacity();
  const double max_jerk = FLAGS_longitudinal_jerk_upper_bound;

  double desired_jerk = (*desired_acc - last_acc) / dt;
  desired_jerk = pnc::Clamp(desired_jerk, min_jerk, max_jerk);
  *desired_acc = last_acc + desired_jerk * dt;
  *desired_acc = pnc::Clamp(*desired_acc, min_acc, max_acc);
}

// 社会车辆纵向限幅：加速上限固定 2.0 m/s²。
void ForwardSimulation::LimitLongitudinalControlSocial(double dt, double velocity, double steer_angle, double wheel_base,
                                                       double last_acc, double* const desired_acc, double min_jerk,
                                                       double min_acc) {
  const double max_acc = 2.0;
  const double max_jerk = FLAGS_longitudinal_jerk_upper_bound;

  double desired_jerk = (*desired_acc - last_acc) / dt;
  desired_jerk = pnc::Clamp(desired_jerk, min_jerk, max_jerk);
  *desired_acc = last_acc + desired_jerk * dt;
  *desired_acc = pnc::Clamp(*desired_acc, min_acc, max_acc);
}

void ForwardSimulation::LimitLongitudinalControlForBorrow(
    double dt, double velocity, double steer_angle, double wheel_base,
    double last_acc, double* const desired_acc, double min_jerk,
    double min_acc, double v_straight_limit) {
  // 1. 与 LimitLongitudinalControl 相同的基础限幅：jerk + 加速度
  const double max_acc = FLAGS_longitudinal_acceleration_upper_bound - 0.5;
  const double max_jerk = FLAGS_longitudinal_jerk_upper_bound;
  double desired_jerk = (*desired_acc - last_acc) / dt;
  desired_jerk = pnc::Clamp(desired_jerk, min_jerk, max_jerk);
  *desired_acc = last_acc + desired_jerk * dt;
  *desired_acc = pnc::Clamp(*desired_acc, min_acc, max_acc);

  // 2a. 方向盘转角→限速表（车轮转角 rad → m/s），线性插值，表外取端点值。
  // 本表仅本函数（LimitLongitudinalControlForBorrow，即借道前向仿真）使用，
  // 不影响其它场景的 LimitLongitudinalControl。
  // 原表在“低车速 + 大转角”处把限速压得极低（0.40 rad → 0.60 m/s），而借道
  // 绕行恰恰必然出现大转角：自车车速已被 PrepareBorrowTargetAndPath 的 v_gate
  // 限在 3 m/s 以内，κ≈0.07 时横向加速度仅 v²κ≈0.1~0.3 m/s²，离 2b 的
  // 2.0 m/s² 上限还远，原表因此与实际物理约束严重脱节，导致借道时规划速度被
  // 压到 0.6 m/s、MCTO 只能一路减速。
  // 现把本表放宽为“只兜底极端转角”（≥0.6 rad 已接近机械极限 0.63 rad）：
  // 常规借道转角区间（0.3~0.5 rad）不再主导限速，真正的限速交给 2b 的横向
  // 加速度模型与 v_straight_limit。
  // 取值原则：借道转角区间（0.2~0.5 rad）给到 1.6~1.9 m/s（约等于 IDM 期望
  // 车速 2 m/s 的一档折减，横向加速度仍只有 0.2~0.5 m/s²），使借道时规划能
  // 持续给正加速度；同时不放到 2.5 m/s 以上——实测过度放开会让规划在更早
  // 的纵向位置贴近目标车（净距掉到 0.4 m）而触发制动，反而在目标车前"停住
  // 不动"。
  constexpr double kCapSteer[] = {0.10, 0.20, 0.35, 0.50, 0.70};
  constexpr double kCapSpeed[] = {2.00, 1.90, 1.75, 1.60, 1.00};
  constexpr int kCapSize = 5;
  const double abs_steer = std::fabs(steer_angle);
  double v_table = kCapSpeed[kCapSize - 1];
  if (abs_steer <= kCapSteer[0]) {
    v_table = kCapSpeed[0];
  } else {
    for (int i = 1; i < kCapSize; ++i) {
      if (abs_steer <= kCapSteer[i]) {
        const double ratio = (abs_steer - kCapSteer[i - 1]) /
                             (kCapSteer[i] - kCapSteer[i - 1]);
        v_table = kCapSpeed[i - 1] +
                  ratio * (kCapSpeed[i] - kCapSpeed[i - 1]);
        break;
      }
    }
  }
  // 2b. 横向加速度模型限速，与表定限速取更保守者
  constexpr double kBorrowLatAccLimit = 2.0;    // m/s²
  constexpr double kBorrowLatSpeedFactor = 0.8;  // 附加折减
  constexpr double kBorrowMinKappa = 1e-3;       // 小于该曲率按直线处理
  double v_safe = std::min(v_straight_limit, v_table);
  if (wheel_base > pnc::kMathEpsilon) {
    const double kappa = std::tan(steer_angle) / wheel_base;
    if (std::fabs(kappa) > kBorrowMinKappa) {
      v_safe = std::min(v_safe,
                        kBorrowLatSpeedFactor *
                            std::sqrt(kBorrowLatAccLimit / std::fabs(kappa)));
    }
  }
  constexpr double kBorrowMinSafeSpeed = 0.3;  // m/s，限速下限
  v_safe = std::max(v_safe, kBorrowMinSafeSpeed);

  // 3. 把 v_safe 折算成 desired_acc 上限
  constexpr double kBorrowConvergeDecel = -0.5;  // m/s²
  const double v_err = v_safe - velocity;
  if (v_err < 0.0) {
    // 已超曲率限速：至少以舒适减速度收敛，不允许维持/加大加速
    *desired_acc =
        std::min(*desired_acc, std::max(v_err / dt, kBorrowConvergeDecel));
  } else {
    // 未达限速：禁止单步加速越过 v_safe
    *desired_acc = std::min(*desired_acc, v_err / dt);
  }
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] LimitLongitudinalControlForBorrow: steer="
          << steer_angle << " v_table=" << v_table
          << " v_straight_limit=" << v_straight_limit
          << " v_safe=" << v_safe << " v=" << velocity
          << " desired_acc_out=" << *desired_acc;
  }
}


double ForwardSimulation::SteerAngleRateLimit(double velocity, double steer_ratio) const {
  const double v = std::fabs(velocity);
  double at_wheel = kSteerRateAtWheel[kSteerRateSize - 1];
  if (v <= kSteerRateSpeed[0]) {
    at_wheel = kSteerRateAtWheel[0];
  } else {
    for (int i = 1; i < kSteerRateSize; ++i) {
      if (v <= kSteerRateSpeed[i]) {
        const double ratio = (v - kSteerRateSpeed[i - 1]) / (kSteerRateSpeed[i] - kSteerRateSpeed[i - 1]);
        at_wheel = kSteerRateAtWheel[i - 1] + ratio * (kSteerRateAtWheel[i] - kSteerRateAtWheel[i - 1]);
        break;
      }
    }
  }
  return at_wheel / steer_ratio / 180.0 * M_PI;
}

void ForwardSimulation::LimitLateralControl(double dt, double velocity, double last_steer_angle, double* const steer_angle) {
  const double max_lateral_acc = FLAGS_lateral_acceleration_bound;
  const double min_lateral_acc = -FLAGS_lateral_acceleration_bound;
  const double max_lateral_jerk = FLAGS_lateral_jerk_bound;
  const double min_lateral_jerk = -FLAGS_lateral_jerk_bound;

  const auto truck_param = pnc::TruckConfigProvider::GetConfig().tractor_config();
  const double steer_angle_limit = truck_param.max_steer_angle() / truck_param.steer_ratio() / 180.0 * M_PI;
  const double steer_angle_rate_limit = SteerAngleRateLimit(velocity, truck_param.steer_ratio());

  double desired_lat_acc = std::pow(velocity, 2) * std::tan(*steer_angle) / wheel_base_;
  double last_lat_acc = std::pow(velocity, 2) * std::tan(last_steer_angle) / wheel_base_;
  double desired_lat_jerk = (desired_lat_acc - last_lat_acc) / dt;
  desired_lat_jerk = pnc::Clamp(desired_lat_jerk, min_lateral_jerk, max_lateral_jerk);
  desired_lat_acc = last_lat_acc + desired_lat_jerk * dt;
  desired_lat_acc = pnc::Clamp(desired_lat_acc, min_lateral_acc, max_lateral_acc);
  *steer_angle = std::atan(desired_lat_acc * wheel_base_ / (std::max(velocity * velocity, 1e-2)));

  double steer_angle_rate = pnc::NormalizeAngle(*steer_angle - last_steer_angle) / dt;
  steer_angle_rate = pnc::Clamp(steer_angle_rate, -steer_angle_rate_limit, steer_angle_rate_limit);
  *steer_angle = pnc::NormalizeAngle(last_steer_angle + steer_angle_rate * dt);
  *steer_angle = pnc::Clamp(*steer_angle, -steer_angle_limit, steer_angle_limit);
}

void ForwardSimulation::LimitLateralControlNoRate(double dt, double velocity, double last_steer_angle, double* const steer_angle) {
  // Enlarge the max/min bounds by 2x compared to LimitLateralControl so that the IDM/social-vehicle simulation is
  // not unnecessarily constrained by the same lateral limits used for CACC (leader-follow) mode.
  constexpr double kScaleFactor = 1.5;
  const double max_lateral_acc = FLAGS_lateral_acceleration_bound * kScaleFactor;
  const double min_lateral_acc = -FLAGS_lateral_acceleration_bound * kScaleFactor;
  const double max_lateral_jerk = FLAGS_lateral_jerk_bound * kScaleFactor;
  const double min_lateral_jerk = -FLAGS_lateral_jerk_bound * kScaleFactor;

  const auto truck_param = pnc::TruckConfigProvider::GetConfig().tractor_config();
  const double steer_angle_limit = truck_param.max_steer_angle() / truck_param.steer_ratio() / 180.0 * M_PI;

  double desired_lat_acc = std::pow(velocity, 2) * std::tan(*steer_angle) / wheel_base_;
  double last_lat_acc = std::pow(velocity, 2) * std::tan(last_steer_angle) / wheel_base_;
  double desired_lat_jerk = (desired_lat_acc - last_lat_acc) / dt;
  desired_lat_jerk = pnc::Clamp(desired_lat_jerk, min_lateral_jerk, max_lateral_jerk);
  desired_lat_acc = last_lat_acc + desired_lat_jerk * dt;
  desired_lat_acc = pnc::Clamp(desired_lat_acc, min_lateral_acc, max_lateral_acc);
  *steer_angle = std::atan(desired_lat_acc * wheel_base_ / (std::max(velocity * velocity, 1e-2)));

  // No steer_angle_rate clamping: the rate limit (SteerAngleRateLimit) is intentionally omitted for this variant.
  *steer_angle = pnc::Clamp(*steer_angle, -steer_angle_limit, steer_angle_limit);
}

double ForwardSimulation::ComputeLcObstacleAvoidanceSteerAndAcc(const State& init_state, double original_steer_angle,
                                                                double wheel_base, const PurePursuitConfigs& pp_params,
                                                                double* desired_acc, const std::string& lc_avoid_target_id) const {
  if (lc_avoid_target_id.empty()) return original_steer_angle;

  // Turn direction: latched leader turn signal (evaluated once per planning cycle in ClosedLoopSimulate, retained
  // for a hold after the signal is switched off).
  // When no signal is latched, fall back to the ego's lateral offset on the platoon leader reference line (ego
  // right -> leader turned left).
  pnc::TurnSignal lc_dir = lc_turn_dir_;
  if (lc_dir != pnc::TurnSignal::TURN_LEFT && lc_dir != pnc::TurnSignal::TURN_RIGHT) {
    if (std::fabs(ego_platoon_l_) > 0.8) {
      lc_dir = (ego_platoon_l_ > 0.0) ? pnc::TurnSignal::TURN_RIGHT : pnc::TurnSignal::TURN_LEFT;
    }
  }
  if (lc_dir != pnc::TurnSignal::TURN_LEFT && lc_dir != pnc::TurnSignal::TURN_RIGHT) {
    return original_steer_angle;
  }
  const double side_sign = (lc_dir == pnc::TurnSignal::TURN_LEFT) ? 1.0 : -1.0;

  // Build ego box from the planning start point, consistent with the obstacle's init_box used in
  // FindNearestLcSideObstacle.
  const pnc::Box2d ego_box = pnc::TruckStateProvider::is_trailer_jointed()
                           ? pnc::TruckHelper::TractorTrailerBox(plannig_start_point_.path_point())
                           : pnc::TruckHelper::TractorBox(plannig_start_point_.path_point());
  const double ego_half_width = ego_box.width() * 0.5;
  const ObstacleInfo* target_obs = nullptr;
  for (const auto& kv : obstacle_groups_) {
    for (const auto& obs : kv.second) {
      if (obs.obst_id == lc_avoid_target_id) {
        target_obs = &obs;
        break;
      }
    }
    if (target_obs != nullptr) break;
  }
  if (target_obs == nullptr) return original_steer_angle;

  // Construct a straight-line path along the social vehicle's heading.
  // Clamp the obstacle heading relative to the ego heading to within ±20° to prevent the PurePursuit lateral offset
  // from pointing the ego in a drastically different direction.
  const double ego_heading = init_state(2);
  double obs_heading = target_obs->bounding_box.heading();
  {
    const double heading_diff = pnc::NormalizeAngle(obs_heading - ego_heading);
    constexpr double kMaxObsHeadingDiff = 20.0 * M_PI / 180.0;
    if (heading_diff > kMaxObsHeadingDiff) {
      obs_heading = ego_heading + kMaxObsHeadingDiff;
    } else if (heading_diff < -kMaxObsHeadingDiff) {
      obs_heading = ego_heading - kMaxObsHeadingDiff;
    }
  }
  const pnc::Vec2d obs_center = target_obs->bounding_box.center();
  constexpr double kPathLength = 20.0;  // m
  constexpr int kNumPoints = 20;
  std::vector<pnc::PathPoint> obs_path;
  obs_path.reserve(kNumPoints);
  for (int i = 0; i < kNumPoints; ++i) {
    const double s = i * kPathLength / kNumPoints;
    pnc::PathPoint pt;
    pt.set_x(obs_center.x() + s * std::cos(obs_heading));
    pt.set_y(obs_center.y() + s * std::sin(obs_heading));
    pt.set_theta(obs_heading);
    pt.set_s(s);
    obs_path.push_back(pt);
  }

  // Lateral offset: keep the ego at a safe distance from the obstacle.
  const double obs_half_width = target_obs->bounding_box.width() * 0.5;
  const double avoidance_offset = obs_half_width + ego_half_width + 1.0;
  const double signed_offset = -side_sign * avoidance_offset;

  // Compute the avoidance steer angle via PurePursuit.
  PurePursuitController avoidance_pp;
  avoidance_pp.Init(wheel_base, pp_params.lookahead_dist_ratio(), pp_params.min_lookahead_dist(), /*use_path_theta=*/true);
  double avoidance_steer = 0.0;
  avoidance_pp.ComputeControlCommandWithShift(obs_path, init_state, signed_offset, &avoidance_steer);

  // Take the steer angle that steers least toward the obstacle: when the social vehicle is on the left (side_sign >
  // 0), choose the smaller angle (less left turn); when on the right, choose the larger angle (less right turn).
  const double final_steer = (side_sign > 0.0) ? std::min(original_steer_angle, avoidance_steer)
                                               : std::max(original_steer_angle, avoidance_steer);
  // If a side obstacle exists (guaranteed here) and ego's lateral offset on the platoon leader reference line
  // exceeds 4 m, force deceleration of at least 0.5 m/s^2 to keep the lane-change avoidance safe.
  if (desired_acc != nullptr && std::fabs(ego_platoon_l_) > 4.0) {
    *desired_acc = std::min(*desired_acc, -0.5);
  }
  return final_steer;
}
}  // namespace planning
}  // namespace deepway
