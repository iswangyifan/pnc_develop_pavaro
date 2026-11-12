/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/brake_prefill/brake_prefill_decider.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <unordered_set>

#include "common/logger.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "platoon/lead_vehicle.h"

namespace deepway {
namespace planning {

void BrakePrefillDecider::Process(const Frame* const frame,
                                  const ReferenceLineInfo* const drive_info,
                                  const bool hnp_controlling,
                                  ADCTrajectory* const trajectory) {
  trajectory->set_brake_prefill_req(false);
  trajectory->set_brake_prefill_reason(0);
  if (!FLAGS_enable_brake_prefill) {
    return;
  }
  const double now = trajectory->header().timestamp_sec();
  const double ego_v = std::fabs(pnc::TruckStateProvider::speed());

  uint32_t reason = 0;
  // 沿用上一帧轨迹的兜底不刹车，不算
  if (trajectory->estop().is_estop() ||
      (drive_info != nullptr && drive_info->brake_risk_info().fallback)) {
    reason |= kFallback;
  }
  reason |= CheckPlannedHardBrake(*trajectory);
  if (drive_info != nullptr) {
    reason |= CheckMctoRisk(*drive_info);
  }
  WorstTarget worst;
  if (frame != nullptr) {
    // 要看到前车刹停点后：v²/(2·阈值) 加延迟段和停车余量，再留 10 m
    const double lookahead = std::max(
        30.0, ego_v * ego_v / (2.0 * FLAGS_brake_prefill_required_decel) +
                  ego_v * FLAGS_brake_prefill_response_delay +
                  FLAGS_brake_prefill_stop_margin + 10.0);
    const auto path = BuildEgoPath(*trajectory, lookahead);
    reason |= CheckInPathObstacles(*frame, path, ego_v, &worst);
  }

  if (!hnp_controlling || ego_v < FLAGS_brake_prefill_min_speed) {
    reason = 0;
    last_trigger_time_ = -1.0e9;
    pause_until_ = -1.0e9;
  }
  // 暂停期间只屏蔽被动原因，有刹车迹象的原因照常请求
  bool paused = now < pause_until_;
  if (paused) {
    reason &= ~kPassiveReasons;
  }
  bool request = reason != 0;
  if (request) {
    last_trigger_time_ = now;
  } else if (!paused &&
             now - last_trigger_time_ < FLAGS_brake_prefill_release_delay) {
    request = true;
    reason = kReleaseHold;
  }
  // 连续请求超过最长保持：被动原因暂停 pause 秒后恢复，重新计时
  if (request) {
    if (request_start_time_ < 0.0) {
      request_start_time_ = now;
    }
    if (!paused &&
        now - request_start_time_ > FLAGS_brake_prefill_max_hold) {
      pause_until_ = now + FLAGS_brake_prefill_pause;
      paused = true;
      reason &= ~kPassiveReasons;
      request = reason != 0;
    }
  }
  if (!request) {
    request_start_time_ = -1.0;
  }
  trajectory->set_brake_prefill_req(request);
  trajectory->set_brake_prefill_reason(reason);

  if (request || reason != last_reason_ || !worst.id.empty()) {
    std::ostringstream mcto;
    if (drive_info != nullptr) {
      for (const auto& o : drive_info->brake_risk_info().obstacles) {
        mcto << o.id << ":" << static_cast<int>(o.kind) << ":"
             << o.conflict_time << " ";
      }
    }
    // logger 不认 std::hex，先拼好
    std::ostringstream reason_hex;
    reason_hex << std::hex << reason;
    ADEBUG << "[BrakePrefill] req=" << request << " reason=0x"
           << reason_hex.str() << " hnp=" << hnp_controlling
           << " paused=" << paused << " ego_v=" << ego_v
           << " worst=" << worst.id << " gap=" << worst.gap
           << " v=" << worst.v << " acc=" << worst.acc
           << " a_req=" << worst.a_req << " a_w=" << worst.a_worst
           << " ttc=" << worst.ttc
           << " mcto=[" << mcto.str() << "]";
  }
  last_reason_ = reason;
}

uint32_t BrakePrefillDecider::CheckPlannedHardBrake(
    const ADCTrajectory& trajectory) {
  for (const auto& p : trajectory.trajectory_point()) {
    if (p.relative_time() < 0.0) {
      continue;
    }
    if (p.relative_time() > FLAGS_brake_prefill_hard_brake_window) {
      break;
    }
    if (p.a() < FLAGS_brake_prefill_hard_brake_acc) {
      return kPlannedHardBrake;
    }
  }
  return 0;
}

uint32_t BrakePrefillDecider::CheckMctoRisk(
    const ReferenceLineInfo& drive_info) {
  for (const auto& o : drive_info.brake_risk_info().obstacles) {
    if (o.conflict_time <= FLAGS_brake_prefill_conflict_time) {
      return kCutIn;
    }
  }
  return 0;
}

uint32_t BrakePrefillDecider::CheckInPathObstacles(
    const Frame& frame, const std::vector<PathPoint>& path, const double ego_v,
    WorstTarget* const worst) {
  const double measure_time = frame.GetPredictionMeasurementTime();
  uint32_t reason = 0;
  double worst_score = -1.0;  // 路径上有目标就记一个，风险为 0 也记
  std::unordered_set<std::string> seen;
  for (const Obstacle* obs : frame.obstacles()) {
    if (obs == nullptr || obs->is_virtual()) {
      continue;
    }
    seen.insert(obs->id());
    // 估计要每帧更新，不管在不在路径上
    const double acc = obs->is_lead_vehicle()
                           ? LeadVehicle::Instance()->acceleration()
                           : EstimateAcc(*obs, measure_time);
    // OCC 速度恒为 0，运动车身上的多边形会被当静止物误触发
    if (obs->is_occ()) {
      continue;
    }
    reason |= EvaluateTarget(*obs, acc, obs->is_lead_vehicle(), path, ego_v,
                             &worst_score, worst);
  }
  for (auto it = estimators_.begin(); it != estimators_.end();) {
    it = seen.count(it->first) > 0 ? std::next(it) : estimators_.erase(it);
  }

  // 领航车不在预测障碍物里，单独判
  const auto* lead = LeadVehicle::Instance();
  if (lead->is_valided() && lead->obstacle_ptr() != nullptr &&
      seen.count(lead->obstacle_ptr()->id()) == 0) {
    reason |= EvaluateTarget(*lead->obstacle_ptr(), lead->acceleration(), true,
                             path, ego_v, &worst_score, worst);
  }
  return reason;
}

uint32_t BrakePrefillDecider::EvaluateTarget(
    const Obstacle& obs, const double acc, const bool is_leader,
    const std::vector<PathPoint>& path, const double ego_v,
    double* const worst_score, WorstTarget* const worst) {
  if (path.size() < 2) {
    return 0;
  }
  const auto& tractor = pnc::TruckConfigProvider::GetConfig().tractor_config();
  const double front = tractor.rear_axle_to_center() +
                       tractor.front_edge_to_center();
  const double half_width = 0.5 * tractor.width() + kLateralMargin;
  const double kInf = std::numeric_limits<double>::infinity();

  std::vector<pnc::Vec2d> corners = obs.polygon().corners();
  if (corners.empty()) {
    obs.bounding_box().GetAllCorners(&corners);
  }
  double s_min = kInf, s_max = -kInf, l_min = kInf, l_max = -kInf;
  bool projected = false;
  for (const auto& c : corners) {
    double s = 0.0, l = 0.0, theta = 0.0;
    if (!ProjectToPath(path, c.x(), c.y(), &s, &l, &theta)) {
      continue;
    }
    projected = true;
    s_min = std::min(s_min, s);
    s_max = std::max(s_max, s);
    l_min = std::min(l_min, l);
    l_max = std::max(l_max, l);
  }
  if (!projected || l_min > half_width || l_max < -half_width ||
      s_max <= front) {
    return 0;
  }
  const double gap = std::max(0.0, s_min - front);

  const auto center = obs.bounding_box().center();
  double cs = 0.0, cl = 0.0, path_theta = 0.0;
  if (!ProjectToPath(path, center.x(), center.y(), &cs, &cl, &path_theta)) {
    path_theta = path.back().theta;
  }
  const double v_long =
      obs.speed() * std::cos(obs.bounding_box().heading() - path_theta);
  const double a_req = RequiredDecel(ego_v, gap, v_long, acc);
  const double closing = ego_v - v_long;
  const double ttc =
      closing > FLAGS_brake_prefill_min_closing_speed ? gap / closing : kInf;

  uint32_t reason = 0;
  if (a_req > FLAGS_brake_prefill_required_decel) {
    reason |= kRequiredDecel;
  }
  if (ttc < FLAGS_brake_prefill_ttc) {
    reason |= kTtc;
  }
  // 领航车有 V2V 加速度、按编队车距跟，不算近距
  const double close_gap = FLAGS_brake_prefill_stop_margin +
                           ego_v * FLAGS_brake_prefill_close_gap_time;
  if (!is_leader && gap < close_gap) {
    reason |= kCloseGap;
  }
  // 社会车可能毫无征兆地急刹（L4-41631、L4-44239 切入后跟 8 s 再 -7 急刹），
  // 按最不利减速度提前判；领航车有 V2V 加速度，不按最不利算
  const double a_worst =
      is_leader ? 0.0
                : RequiredDecel(ego_v, gap, v_long,
                                -FLAGS_brake_prefill_worst_lead_decel);
  if (a_worst > FLAGS_brake_prefill_required_decel) {
    reason |= kWorstLeadBrake;
  }
  const double score = std::max(
      {a_req / FLAGS_brake_prefill_required_decel,
       a_worst / FLAGS_brake_prefill_required_decel,
       FLAGS_brake_prefill_ttc / std::max(ttc, 1.0e-3),
       is_leader ? 0.0 : close_gap / std::max(gap, 0.1)});
  if (score > *worst_score) {
    *worst_score = score;
    worst->id = obs.id();
    worst->gap = gap;
    worst->v = v_long;
    worst->acc = acc;
    worst->a_req = a_req;
    worst->a_worst = a_worst;
    worst->ttc = ttc;
  }
  return reason;
}

double BrakePrefillDecider::RequiredDecel(const double ego_v, const double gap,
                                          const double lead_v,
                                          const double lead_acc) {
  double lead_stop_dist = 0.0;
  if (lead_v >= kLeadStoppedSpeed) {
    if (lead_acc > -kLeadBrakingAcc) {
      return 0.0;  // 前车没在刹，追近由 TTC 管
    }
    lead_stop_dist = lead_v * lead_v / (-2.0 * lead_acc);
  }
  const double room = gap + lead_stop_dist - FLAGS_brake_prefill_stop_margin -
                      ego_v * FLAGS_brake_prefill_response_delay;
  if (room <= 0.1) {
    return std::numeric_limits<double>::infinity();
  }
  return ego_v * ego_v / (2.0 * room);
}

std::vector<BrakePrefillDecider::PathPoint> BrakePrefillDecider::BuildEgoPath(
    const ADCTrajectory& trajectory, const double min_length) {
  std::vector<PathPoint> path;
  for (const auto& p : trajectory.trajectory_point()) {
    if (p.relative_time() < 0.0) {
      continue;
    }
    PathPoint pt;
    pt.x = p.path_point().x();
    pt.y = p.path_point().y();
    pt.theta = p.path_point().theta();
    if (!path.empty()) {
      const double ds = std::hypot(pt.x - path.back().x, pt.y - path.back().y);
      if (ds < 0.05) {
        continue;
      }
      pt.s = path.back().s + ds;
    }
    path.push_back(pt);
  }
  if (path.empty()) {
    return path;
  }
  // 停车轨迹路径很短，沿末端航向延长到能看到前方目标
  constexpr double kExtendStep = 2.0;
  while (path.back().s < min_length) {
    PathPoint pt = path.back();
    pt.x += kExtendStep * std::cos(pt.theta);
    pt.y += kExtendStep * std::sin(pt.theta);
    pt.s += kExtendStep;
    path.push_back(pt);
  }
  return path;
}

bool BrakePrefillDecider::ProjectToPath(const std::vector<PathPoint>& path,
                                        const double x, const double y,
                                        double* const s, double* const l,
                                        double* const theta) {
  if (path.size() < 2) {
    return false;
  }
  double best_dist = std::numeric_limits<double>::infinity();
  bool outside = false;
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    const auto& a = path[i];
    const auto& b = path[i + 1];
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double len = std::hypot(dx, dy);
    if (len < 1.0e-6) {
      continue;
    }
    const double raw_t = ((x - a.x) * dx + (y - a.y) * dy) / (len * len);
    const double t = std::min(1.0, std::max(0.0, raw_t));
    const double px = a.x + t * dx;
    const double py = a.y + t * dy;
    const double dist = std::hypot(x - px, y - py);
    if (dist < best_dist) {
      best_dist = dist;
      *s = a.s + t * len;
      *l = (dx * (y - a.y) - dy * (x - a.x)) / len;  // 左正
      *theta = std::atan2(dy, dx);
      outside = (i == 0 && raw_t < 0.0) ||
                (i + 2 == path.size() && raw_t > 1.0);
    }
  }
  return std::isfinite(best_dist) && !outside;
}

double BrakePrefillDecider::EstimateAcc(const Obstacle& obstacle,
                                        const double measure_time) {
  const double v = obstacle.speed();
  if (measure_time <= 0.0) {
    return obstacle.acceleration();
  }
  auto& est = estimators_[obstacle.id()];
  auto& samples = est.samples;
  // 时间倒退或断档超过窗口就重来；同一帧预测不重复加
  if (!samples.empty() && (measure_time < samples.back().first ||
                           measure_time - samples.back().first > kAccWindow)) {
    samples.clear();
  }
  if (samples.empty()) {
    est.first_time = measure_time;
    est.has_acc = false;
    samples.emplace_back(measure_time, v);
    est.last_raw_v = v;
  } else if (measure_time > samples.back().first) {
    // 速度台阶、来回跳是感知问题：这一步的变化换成按当前估计应有的变化
    const double dt = measure_time - samples.back().first;
    const double expect = (est.has_acc ? est.last_acc : 0.0) * dt;
    double dv = v - est.last_raw_v;
    if (std::fabs(dv) > kAccJumpSpeed && std::fabs(dv - expect) > kAccJumpSpeed) {
      dv = expect;
    }
    samples.emplace_back(measure_time, samples.back().second + dv);
    est.last_raw_v = v;
  }
  while (measure_time - samples.front().first > kAccWindow) {
    samples.pop_front();
  }

  double acc = est.has_acc ? est.last_acc : obstacle.acceleration();
  const double span = samples.back().first - samples.front().first;
  if (samples.size() >= 3 && span >= kAccMinSpan &&
      measure_time - est.first_time >= kAccWarmUp) {
    acc = std::min(kAccMax, std::max(kAccMin, FitSlope(samples)));
    est.last_acc = acc;
    est.has_acc = true;
  }
  if (v < kAccStaticSpeed && acc > 0.0) {
    acc = 0.0;
  }
  return acc;
}

double BrakePrefillDecider::FitSlope(
    const std::deque<std::pair<double, double>>& samples) {
  double mean_t = 0.0;
  double mean_v = 0.0;
  for (const auto& sample : samples) {
    mean_t += sample.first;
    mean_v += sample.second;
  }
  mean_t /= static_cast<double>(samples.size());
  mean_v /= static_cast<double>(samples.size());
  double num = 0.0;
  double den = 0.0;
  for (const auto& sample : samples) {
    const double dt = sample.first - mean_t;
    num += dt * (sample.second - mean_v);
    den += dt * dt;
  }
  return den > 1.0e-9 ? num / den : 0.0;
}

}  // namespace planning
}  // namespace deepway
