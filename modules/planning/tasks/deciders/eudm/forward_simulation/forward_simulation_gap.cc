/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// ForwardSimulation 的 gap（空隙博弈）部分，从 forward_simulation.cc 拆分而来： FindGapVehicles / ApplyGapBasedPlanning
// 及仅被它们调用的辅助函数 （GetGapReferenceLine、ReachableGapLane、FindEgoLaneBlockingVehicle、 GapCutInCatchUpInfeasible）。
// 成员函数声明仍全部保留在 forward_simulation.h；
// 本文件与主文件共享的私有静态成员（obstacle_groups_、lat_track_offset_、lead_vehicle_target_lane_id_、 plannig_start_point_ 等）的定义保留在
// forward_simulation.cc，这里通过头文件声明直接访问，行为与拆分前完全一致。

#include "tasks/deciders/eudm/forward_simulation/forward_simulation.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <unordered_set>
#include <vector>

#include "common/logger/logger.h"
#include "common/math/box2d.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/util/coordinate.h"
#include "common/util/truck_helper.h"
#include "platoon/lead_vehicle.h"
#include "pnc_map/topology_cognition/road_topology_helper.h"

namespace deepway {
namespace planning {
// 横向贴边开关（ApplyGapBasedPlanning）：关闭时不做任何 lat_track_offset 偏移与跨步保持，
// PF 候选的仿真轨迹就是“直接并入跟领航”，与 LK 候选（留在原车道）的“并入 vs 等待”完全交给代价打分决定。
DEFINE_bool(enable_eudm_gap_lateral, true, "apply gap-based lateral creep offset; false lets PF/LK cost comparison decide merge vs wait");

// Gap 加塞优化 1（FindGapVehicles）：自车整体位于加塞社会车辆后方，且满足 A（加赛车紧贴领航后方）/ B（自车落后加赛车很多）/ C（自车道前方有阻挡慢车）之一时，
// 把 gap front 从领航车改判为加塞车，再找加塞车后方车辆作为新的gap rear；无 gap rear 则不做贴边博弈。
DEFINE_bool(enable_eudm_gap_cutin_front_reassign, true, "reassign gap front to the cut-in vehicle behind the lead");

// Gap 加塞优化 2（FindGapVehicles）：A/B/C 改判命中后再用运动学追及判定（GapCutInCatchUpInfeasible）复核：
// 在剩余仿真时间内自车（考虑自车车道前方慢车压速）能追到与加塞车并排则不改判。 关闭时只按 A/B/C 几何判据改判。
DEFINE_bool(enable_eudm_gap_catchup_gate, false, "use kinematic catch-up check to trigger the gap front reassignment");

// 断头路放宽：自车道剩余长度低于阈值时按压力线性放宽 gap 所需尺寸（压力在 FindGapVehicles 每动作算一次），并在 ApplyGapBasedPlanning 里绕过 offset 跨步保持强制复判。
DEFINE_bool(enable_eudm_gap_deadend_relax, true, "relax gap thresholds and bypass offset persistence near lane end");

// 前方静止车放宽：自车道前方有静止阻挡车（v < 2.0 m/s，FindGapVehicles 每动作查一次并换算成压力）时，与断头压力取大触发 urgent_cut_in。
DEFINE_bool(enable_eudm_gap_static_ahead_relax, true, "relax gap thresholds and bypass offset persistence when a stopped vehicle blocks the ego lane ahead");

// 第三路压力（离领航车过远）：自车车头到领航车车尾的距离越大压力越大（方向与断头/静止两路相反），用于编队跟不上的场景。
DEFINE_bool(enable_eudm_gap_lead_ahead_relax, false, "pressure grows as the ego falls behind the lead vehicle, relax gap thresholds and bypass offset persistence");

// 第四路压力（等待超时）：长时间存在 gap 后车（即自车因旁道车辆拿不到并入窗口）时，按规划帧累计等待时长，5 s 起压、10 s 饱和。
DEFINE_bool(enable_eudm_gap_wait_pressure, true, "pressure grows while a gap rear vehicle keeps blocking the merge, including after the cut-in front reassignment");

std::shared_ptr<ReferenceLineInfo> ForwardSimulation::GetGapReferenceLine(Frame* const frame, const DcpAction& action,
                                                                          const pnc::Vec2d& ego_xy) {
  // 逆向参考线防御（r47/r49）：对向道路画的中心线 s 轴与自车行驶方向相反，gap 判据全建立在
  // "s 沿行驶方向增大"之上，会整体颠倒（领航 s_f<ego_s、front_blocking 恒真、贴边永不结束）。
  // 取**自车投影点处的局部切向**判向（r49 教训：全局首末弦向拦不住带回折/局部反向的畸形线）。
  // 投影失败或切向与自车航向差 >90° 一律返回 nullptr（fail-closed：方向不可信=不贴边，照常直接跟领航线）。
  auto drop_if_reversed = [this](const std::shared_ptr<ReferenceLineInfo>& ref_line) -> std::shared_ptr<ReferenceLineInfo> {
    if (ref_line == nullptr) return nullptr;
    const auto& line = ref_line->reference_line();
    const pnc::Vec2d ego_start_xy(plannig_start_point_.path_point().x(), plannig_start_point_.path_point().y());
    pnc::SLPoint ego_start_sl;
    if (!line.XYToSL(ego_start_xy, &ego_start_sl)) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] FindGap: lane " << line.id() << " ego projection failed, return";
      }
      return nullptr;
    }
    const double heading_diff = std::fabs(pnc::NormalizeAngle(
        line.GetReferencePoint(ego_start_sl.s()).theta() - plannig_start_point_.path_point().theta()));
    if (heading_diff > M_PI_2) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] FindGap: lane " << line.id() << " reversed against ego heading, diff="
              << heading_diff << ", return";
      }
      return nullptr;
    }
    return ref_line;
  };

  // Lane change action: keep current behavior (target lane).
  if (action.lat_action() == EudmLatAction::LANE_CHANGE_LEFT) return drop_if_reversed(frame->GetLeftReferenceLineInfo());
  if (action.lat_action() == EudmLatAction::LANE_CHANGE_RIGHT) return drop_if_reversed(frame->GetRightReferenceLineInfo());
  if (action.lat_action() == EudmLatAction::PLATOON_FOLLOWING) {
    // Follow mode: if ego is changing lanes, use the lane in the direction of the lead vehicle's lane change.
    const pnc::Vec2d start_xy(plannig_start_point_.path_point().x(), plannig_start_point_.path_point().y());
    // const pnc::Vec2d start_xy(pnc::TruckStateProvider::tractor_x(), pnc::TruckStateProvider::tractor_y());
    pnc::TurnSignal lc_dir = LeadVehicle::Instance()->lane_change_direction();
    if (lc_dir == pnc::TurnSignal::TURN_LEFT) return drop_if_reversed(ReachableGapLane(frame->GetLeftReferenceLineInfo(), start_xy));
    if (lc_dir == pnc::TurnSignal::TURN_RIGHT) return drop_if_reversed(ReachableGapLane(frame->GetRightReferenceLineInfo(), start_xy));
    // Lead and ego not on the same lane → use the lead vehicle's lane.
    std::string lead_lane_id = lead_vehicle_target_lane_id_;
    if (!lead_lane_id.empty()) {
      std::string ego_lane_id = FindEgoLaneId(frame, ego_xy);
      if (ego_lane_id.empty() || lead_lane_id != ego_lane_id) {
        auto lead_ref_line = frame->FindReferenceLineInfoById(lead_lane_id);
        if (lead_ref_line != nullptr) return drop_if_reversed(ReachableGapLane(lead_ref_line, start_xy));
      }
    }
    // Follow mode without lane change and lead/ego on the same lane: no gap lookup needed.
    return nullptr;
  }
  return nullptr;
}

std::shared_ptr<ReferenceLineInfo> ForwardSimulation::ReachableGapLane(const std::shared_ptr<ReferenceLineInfo>& ref_line,
                                                                       const pnc::Vec2d& start_xy) {
  // 紧邻车道这个距离不超过本车道宽（2~3m），隔了一整条车道就超过 5m。
  constexpr double kMaxDistToLaneEdge = 4.0;  // m
  if (ref_line == nullptr) return nullptr;
  pnc::SLPoint start_sl;
  if (!ref_line->reference_line().XYToSL(start_xy, &start_sl)) return ref_line;
  const double dist_to_edge = std::fabs(start_sl.l()) - ref_line->reference_line().lane_width() * 0.5;
  if (dist_to_edge > kMaxDistToLaneEdge) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] FindGap: lane " << ref_line->reference_line().id() 
            << " is " << dist_to_edge << "m away, not a gap lane";
    }
    return nullptr;
  }
  return ref_line;
}

void ForwardSimulation::FindGapVehicles(Frame* const frame, EudmScenario* const scenario, const DcpAction& action,
                                        std::string* gap_front_id, std::string* gap_rear_id, std::string* gap_lane_id,
                                        double* gap_pressure, int action_layer) {
  gap_front_id->clear();
  gap_rear_id->clear();
  
  if (gap_pressure != nullptr) *gap_pressure = 0.0;

  // 贴边 offset 层状态入口：本函数每动作层调一次，层号由 SimulateOneFuture 的循环变量透传（action_layer，从 1 起）；
  // action_layer==1 即新 future 的首个动作层，同时复位层 1 结果，future 间完全重算。
  gap_layer_idx_ = action_layer;
  if (action_layer <= 1) {
    gap_layer1_valid_ = false;
  }
  gap_step0_cache_valid_ = false;

  // 当前仿真步（= 本动作序列起点）的自车轨迹点与包围盒，阻挡车查找与加塞追及判定共用。
  const auto& ego_step_pt = scenario->ego_trajectory(scenario->ego_trajectory_size() - 1);
  const pnc::Box2d ego_step_box = pnc::TruckStateProvider::is_trailer_jointed()
                                ? pnc::TruckHelper::TractorTrailerBox(ego_step_pt.path_point())
                                : pnc::TruckHelper::TractorBox(ego_step_pt.path_point());

  // 自车盒：侧向 gap 后车候选、同侧判定与加塞条件 A/B 共用，不再各分支重复构造。
  const pnc::Box2d ego_start_box = pnc::TruckStateProvider::is_trailer_jointed()
                                 ? pnc::TruckHelper::TractorTrailerBox(plannig_start_point_.path_point())
                                 : pnc::TruckHelper::TractorBox(plannig_start_point_.path_point());
  // pnc::PathPoint ego_start_pp_real;
  // ego_start_pp_real.set_x(pnc::TruckStateProvider::tractor_x());
  // ego_start_pp_real.set_y(pnc::TruckStateProvider::tractor_y());
  // ego_start_pp_real.set_theta(pnc::TruckStateProvider::tractor_heading());
  // const pnc::Box2d ego_start_box = pnc::TruckStateProvider::is_trailer_jointed()
  //                                ? pnc::TruckHelper::TractorTrailerBox(ego_start_pp_real)
  //                                : pnc::TruckHelper::TractorBox(ego_start_pp_real);

  // 领航车 id：从单例取一次，阻挡车查找与后续 gap front 分派共用。
  std::string lead_id;
  if (LeadVehicle::Instance()->is_valided() && LeadVehicle::Instance()->obstacle_ptr() != nullptr) {
    lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
  }

  // 大曲率弯道下 gap 查找不可靠，直接返回
  {
    const double kappa = plannig_start_point_.path_point().kappa();
    const double turn_radius = std::abs(kappa) > pnc::kMathEpsilon ? 1.0 / std::abs(kappa) : std::numeric_limits<double>::max();
    if (turn_radius < 50.0) return;
  }

  // Only lane change / follow mode actions need a gap.
  if (action.lat_action() != EudmLatAction::LANE_CHANGE_LEFT && action.lat_action() != EudmLatAction::LANE_CHANGE_RIGHT &&
      action.lat_action() != EudmLatAction::PLATOON_FOLLOWING) {
    // AINFO << "[EUDM/ForwardSim] FindGap: not a lane change/follow action, return";
    return;
  }

  const pnc::Vec2d ego_xy(ego_step_pt.path_point().x(), ego_step_pt.path_point().y());
  // 自车最近非领航道：虚拟车道/领航变道例外/侧向候选三处判定结果相同，只查一次。
  const std::string ego_lane_id = FindEgoLaneId(frame, ego_xy);

  auto ego_target_ref_line = GetGapReferenceLine(frame, action, ego_xy);
  if (ego_target_ref_line == nullptr) {
    if (FLAGS_enable_eudm_debug_print) { AINFO << "[EUDM/ForwardSim] FindGap: no gap reference line, return"; }
    return;
  }

  std::string target_lane_id_val = ego_target_ref_line->reference_line().id();
  if (gap_lane_id != nullptr) { *gap_lane_id = target_lane_id_val; }

  // 自车车道或目标车道是虚拟车道线（收费广场等，地上没有线），不按车道找 gap、偏移参考线，照常跟领航车线。
  {
    constexpr double kPreviewDist = 10.0;  // m，同 lane_decider
    auto is_virtual_lane = [&](const std::shared_ptr<ReferenceLineInfo>& ref_line) {
          pnc::SLPoint sl;
          if (ref_line == nullptr || !ref_line->reference_line().XYToSL(ego_xy, &sl)) return false;
          pnc::LaneMarkingType left, right;
          ref_line->reference_line().GetLaneMarkingType(sl.s() + kPreviewDist, &left, &right);
          return left == pnc::LaneMarkingType::LBR_MARKING_VIRTUAL ||
                 right == pnc::LaneMarkingType::LBR_MARKING_VIRTUAL;
        };
    if (is_virtual_lane(ego_target_ref_line) || (!ego_lane_id.empty() && 
        is_virtual_lane(frame->FindReferenceLineInfoById(ego_lane_id)))) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] FindGap: virtual lane marking on lane " << target_lane_id_val
              << " or ego lane " << ego_lane_id << ", return";
      }
      return;
    }
  }

  // Gap lookup is normally skipped when the target lane is the platoon follow ref line.
  // Exception (leader lane-change, so ApplyGapBasedPlanning can still offset the ego),
  // judged by either:
  // 1. the ego's projection on the platoon ref line lands laterally farther on the ego
  //    lane than the leader (l_ego_proj > l_leader - 0.25) and the leader is clearly out
  //    of the ego lane (l_leader > half ego lane width); or
  // 2. leader / projection is ~2 lane-half-widths off the ego lane center.
  {
    auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
    if (platoon_ref_line != nullptr && target_lane_id_val == platoon_ref_line->reference_line().id()) {
      bool keep_gap_lookup = false;
      if (!ego_lane_id.empty()) {
        auto ego_ref_line = frame->FindReferenceLineInfoById(ego_lane_id);
        if (ego_ref_line != nullptr) {
          // Leader lateral distance on the ego lane.
          double lead_l_on_current = std::numeric_limits<double>::max();
          if (LeadVehicle::Instance()->is_valided()) {
            const auto& lv_pt = LeadVehicle::Instance()->current_path_point();
            pnc::SLPoint lv_sl;
            if (ego_ref_line->reference_line().XYToSL(pnc::Vec2d(lv_pt.x(), lv_pt.y()), &lv_sl)) {
              lead_l_on_current = std::fabs(lv_sl.l());
            }
          }
          // The ego's projection point on the platoon follow reference line,projected onto the ego lane.
          double platoon_l_on_current = -std::numeric_limits<double>::max();
          double ego_l_on_platoon = -std::numeric_limits<double>::max();
          const auto& platoon_ref_line_geometry = platoon_ref_line->reference_line();
          pnc::SLPoint ego_sl_on_platoon;
          if (platoon_ref_line_geometry.length() > pnc::kMathEpsilon && platoon_ref_line_geometry.XYToSL(ego_xy, &ego_sl_on_platoon)) {
            ego_l_on_platoon = std::fabs(ego_sl_on_platoon.l());
            const pnc::PathPoint ego_pt_on_platoon =
                platoon_ref_line_geometry.GetReferencePoint(ego_sl_on_platoon.s());
            pnc::SLPoint platoon_sl_on_current;
            if (ego_ref_line->reference_line().XYToSL(pnc::Vec2d(ego_pt_on_platoon.x(), ego_pt_on_platoon.y()), &platoon_sl_on_current)) {
              platoon_l_on_current = std::fabs(platoon_sl_on_current.l());
            }
          }
          // Half width of the ego's own lane: the leader must be more than half a lane away from the ego lane centerline,
          // so that a leader moving back into the ego lane does not trigger the exception.
          const double ego_lane_half_width = ego_ref_line->reference_line().lane_width() * 0.5;
          // 0.25 m tolerance: the platoon follow reference line only needs to be laterally at least as far as the leader.
          keep_gap_lookup = ((platoon_l_on_current > lead_l_on_current - 0.25) && (ego_l_on_platoon > ego_lane_half_width)) ||
                            (lead_l_on_current > ego_lane_half_width * 2 - 0.25) ||
                            (platoon_l_on_current > ego_lane_half_width * 2 - 0.25);
        }
      }
      if (!keep_gap_lookup) {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] FindGap: target_lane=" << target_lane_id_val << " is platoon follow ref line, return";
        }
        return;
      }
    }
  }

  // 自车道前方最近阻挡车：供加塞改判条件 C 与下方静止压力共用，静止/慢车按速度分类。
  EgoLaneBlocker local_blocker;
  if (!ego_lane_id.empty()) {
    local_blocker.id = FindEgoLaneBlockingVehicle(frame, ego_step_box, ego_lane_id, lead_id,
                                                  &local_blocker.v, &local_blocker.longi);
  }

  auto it = obstacle_groups_.find(target_lane_id_val);
  const bool has_gap_obst_group = (it != obstacle_groups_.end() && !it->second.empty());
  if (!has_gap_obst_group) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] FindGap: target_lane=" << target_lane_id_val << " not in obstacle_groups_ or empty";
    }
  }

  // Variables that depend on obst_group are computed inside the if block below.
  int rear_idx = -1;
  int front_idx = -1;
  // Gap-rear candidate behind the lead vehicle (largest s < lead_s), taken from the target lane group or from the
  // ego-lane side vehicles.
  std::string lead_rear_id;
  double lead_rear_s = -std::numeric_limits<double>::max();

  // Project ego XY onto target lane to get longitudinal position
  pnc::SLPoint ego_sl;
  if (!ego_target_ref_line->reference_line().XYToSL(ego_xy, &ego_sl)) {
    if (FLAGS_enable_eudm_debug_print) { AINFO << "[EUDM/ForwardSim] FindGap: XYToSL failed, return"; }
    return;
  }
  const double ego_s = ego_sl.s();

  // Build a set of obstacle IDs to skip for gap finding: traffic cones and pedestrians.
  // These should not be considered as gap vehicles.
  std::unordered_set<std::string> skip_gap_ids;
  for (int ki = 0; ki < scenario->key_obstacles_size(); ++ki) {
    const auto& key_obs = scenario->key_obstacles(ki);
    const auto& pov = key_obs.obstacle();
    const bool is_cone = pov.sub_type() == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
        pov.sub_type() == pnc::PerceptionObstacle::ST_OTHER_CONE;
    const bool is_pedestrian = pov.sub_type() == pnc::PerceptionObstacle::ST_PEDESTRIAN;
    if (is_cone || is_pedestrian) { skip_gap_ids.insert(key_obs.id()); }
  }

  // Gap front defaults to the lead vehicle, obtained from the LeadVehicle singleton.
  // Gap rear is the vehicle on the gap lane immediately behind the lead vehicle's projection onto the gap lane
  // (largest s < lead_s).
  // This loops over ALL obstacle_groups_, not just the target lane, so it is independent of has_gap_obst_group.
  double lead_s = -1.0;
  pnc::Box2d lead_bounding_box(0, 0, 0, 0, 0);
  if (!lead_id.empty()) {
    // Find the lead vehicle's latest simulated bounding box and project it onto the gap (target) reference line to
    // get its start_s.
    for (const auto& kv : obstacle_groups_) {
      for (const auto& obs : kv.second) {
        if (obs.is_lead_vehicle && !obs.is_ego && obs.obst_id == lead_id) {
          lead_bounding_box = obs.bounding_box;
          SLBoundary lead_sl_boundary;
          if (ego_target_ref_line->reference_line().GetSLBoundaryFast(obs.bounding_box, &lead_sl_boundary)) {
            lead_s = lead_sl_boundary.start_s();
          }
          break;
        }
      }
      if (lead_s >= 0.0) break;
    }
  }

  // obst_group-dependent computations (rear_idx, front_idx, lead_rear_id)
  if (has_gap_obst_group) {
    const auto& obst_group = it->second;

    // Find rear vehicle: largest s < ego_s, front: smallest s > ego_s
    for (size_t j = 0; j < obst_group.size(); ++j) {
      if (obst_group[j].is_ego) continue;
      if (skip_gap_ids.count(obst_group[j].obst_id)) continue;
      double s = (obst_group[j].sl_boundary.start_s() + obst_group[j].sl_boundary.end_s()) / 2.0;
      if (s < ego_s) {
        rear_idx = static_cast<int>(j);
      } else if (s > ego_s && front_idx < 0) {
        front_idx = static_cast<int>(j);
        break;  // sorted by s, first one > ego_s is the front
      }
    }

    // lead_rear: largest s < lead_s
    if (lead_s >= 0.0) {
      for (size_t j = 0; j < obst_group.size(); ++j) {
        if (obst_group[j].is_ego) continue;
        if (skip_gap_ids.count(obst_group[j].obst_id)) continue;
        double s = obst_group[j].sl_boundary.end_s();
        if (s < lead_s && s > lead_rear_s) {
          lead_rear_s = s;
          lead_rear_id = obst_group[j].obst_id;
        }
      }
    }
  }

  // Ego-lane side gap-rear candidate: same selection as FindNearestLcSideObstacle, but the side is the lead
  // vehicle's side.
  if (lead_s >= 0.0) {
    const auto side_it = obstacle_groups_.find(ego_lane_id);
    if (!ego_lane_id.empty() && side_it != obstacle_groups_.end()) {
      const pnc::Box2d& ego_box = ego_start_box;
      const double ego_heading = ego_box.heading();
      const double cos_h = std::cos(ego_heading);
      const double sin_h = std::sin(ego_heading);
      const pnc::Vec2d ego_center = ego_box.center();
      const double ego_half_width = ego_box.width() * 0.5;
      const double ego_half_length = ego_box.length() * 0.5;
      const pnc::Vec2d lead_rel = lead_bounding_box.center() - ego_center;
      const double lead_lateral = -lead_rel.x() * sin_h + lead_rel.y() * cos_h;
      for (const auto& obs : side_it->second) {
        if (obs.is_ego || obs.is_lead_vehicle) continue;
        if (skip_gap_ids.count(obs.obst_id)) continue;
        if (obs.obst_id == lead_id) continue;
        // Same filters as FindNearestLcSideObstacle.
        if (obs.is_static || obs.sub_type == pnc::PerceptionObstacle::ST_PEDESTRIAN ||
                             obs.sub_type == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
                             obs.sub_type == pnc::PerceptionObstacle::ST_OTHER_CONE) {
          continue;
        }
        if (std::fabs(pnc::NormalizeAngle(obs.pt.path_point().theta() - ego_heading)) > M_PI_4) continue;
        // Only vehicles on the lead vehicle's side and outside the ego body.
        const pnc::Vec2d rel(obs.init_box.center().x() - ego_center.x(), obs.init_box.center().y() - ego_center.y());
        const double lat = -rel.x() * sin_h + rel.y() * cos_h;
        if (lead_lateral * lat <= 0.0) continue;
        if (std::fabs(lat) <= ego_half_width) continue;
        // Longitudinal overlap with the ego body.
        {
          double min_lon = std::numeric_limits<double>::max();
          double max_lon = -std::numeric_limits<double>::max();
          for (const auto& corner : obs.init_box.corners()) {
            const pnc::Vec2d v = corner - ego_center;
            const double lon = v.x() * cos_h + v.y() * sin_h;
            min_lon = std::min(min_lon, lon);
            max_lon = std::max(max_lon, lon);
          }
          if (max_lon < -ego_half_length + 0.1 || min_lon > ego_half_length) continue;
        }
        // Box-to-box distance < 1.5 m.
        if (pnc::Box2d::ApproximateDistance(ego_box, obs.init_box) >= 1.5) continue;
        // Align onto the gap lane to compare s.
        SLBoundary obs_sl_on_target;
        if (!ego_target_ref_line->reference_line().GetSLBoundaryFast(obs.bounding_box, &obs_sl_on_target)) continue;
        const double s = obs_sl_on_target.end_s();
        if (s < lead_s && s > lead_rear_s) {
          lead_rear_s = s;
          lead_rear_id = obs.obst_id;
        }
      }
    }
  }

  // If no gap rear found on the target lane behind the lead, try overlapping lanes (e.g. merge lanes).
  // Use IsObstacleInFront to check if the lead vehicle is ahead of the obstacle on the overlapping lane, qualifying as a gap rear candidate.
  // Also search the platoon ref line when the target lane is not the platoon ref line, so that obstacles on the
  // platoon ref line (e.g. a social vehicle behind the leader) can be found as gap rear candidates.
  if (lead_rear_id.empty() && lead_s >= 0.0) {
    AINFO << "[EUDM/ForwardSim] FindGap: overlap lane true";
    // Determine the platoon ref line id for the extended search below.
    std::string platoon_ref_line_id;
    auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
    if (platoon_ref_line != nullptr) { platoon_ref_line_id = platoon_ref_line->reference_line().id(); }
    for (const auto& kv : obstacle_groups_) {
      if (kv.first == target_lane_id_val) continue;
      const auto ot = RoadTopologyHelper::Instance()->OverlapType(target_lane_id_val, kv.first);
      // Accept this lane if it has a split overlap with the target lane, OR if it is the platoon ref line (even without
      // split overlap).
      const bool is_platoon_ref = !platoon_ref_line_id.empty() && kv.first == platoon_ref_line_id;

      if (ot == OverlapInfo::kSplit) {
        // Split overlap lane: search for gap rear among obstacles before the split point (those past the split have
        // diverged from the target lane).
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] FindGap: overlap lane=" << kv.first << " (split)";
        }
        const auto overlap_range = RoadTopologyHelper::Instance()->OverlapInfoRange(kv.first);
        for (const auto& obs : kv.second) {
          if (obs.is_ego) continue;
          if (skip_gap_ids.count(obs.obst_id)) continue;
          if (obs.obst_id == lead_id) continue;
          const double obs_init_end = obs.init_sl_boundary.end_s();
          const double split_end = overlap_range.empty() ? std::numeric_limits<double>::max() : overlap_range.back();
          if (obs_init_end >= split_end) continue;
          if (IsObstacleInFront(obs.bounding_box, lead_bounding_box, 0.0)) {
            *gap_rear_id = obs.obst_id;
            if (FLAGS_enable_eudm_debug_print) {
              AINFO << "[EUDM/ForwardSim] FindGap: overlap_lead_rear found=" << obs.obst_id << " from_lane=" << kv.first << " (split)";
            }
            break;
          }
        }
        if (!gap_rear_id->empty()) break;
      } else if (is_platoon_ref) {
        // Platoon ref line: no split boundary, search all obstacles.
        // Additional check: the lead vehicle and the candidate obstacle must be on the same side of the ego (both left or
        // both right).
        const double ego_heading = ego_start_box.heading();
        const pnc::Vec2d ego_center = ego_start_box.center();
        const pnc::Vec2d ego_lat_dir(-std::sin(ego_heading), std::cos(ego_heading));
        const pnc::Vec2d lead_rel = lead_bounding_box.center() - ego_center;
        const double lead_lateral = lead_rel.x() * ego_lat_dir.x() + lead_rel.y() * ego_lat_dir.y();
        for (const auto& obs : kv.second) {
          if (obs.is_ego) continue;
          if (skip_gap_ids.count(obs.obst_id)) continue;
          if (obs.obst_id == lead_id) continue;
          // Same-side check: obstacle must be on the same side as the lead vehicle relative to the ego's heading direction.
          const pnc::Vec2d obs_rel = obs.bounding_box.center() - ego_center;
          const double obs_lateral = obs_rel.x() * ego_lat_dir.x() + obs_rel.y() * ego_lat_dir.y();
          if (lead_lateral * obs_lateral < 0.0) continue;
          if (IsObstacleInFront(obs.bounding_box, lead_bounding_box, 0.0)) {
            *gap_rear_id = obs.obst_id;
            break;
          }
        }
        if (!gap_rear_id->empty()) break;
      }
    }
  }

  // 断头/静止车/离领航过远/等待超时四路压力：前三路按动作序列起点位姿算一次，与 gap 车辆同粒度；第四路是跨帧累计的等待时长（见下）。
  // d_soft=开始线性放宽阈值，d_hard=放宽饱和阈值。各路压力独立命名，最终取大作为 gap_pressure。
  const double v_action = std::max(ego_step_pt.v(), 0.0);
  const double d_soft = std::max(100.0, 5.0 * v_action);  // 开始放宽（100m 或 5s 车程）
  const double d_hard = std::max(30.0, 2.0 * v_action);   // 放宽饱和（30m 或 2s 车程）
  auto linear_pressure = [&](double remaining) {
    return std::min(1.0, std::max(0.0, (d_soft - remaining) / (d_soft - d_hard)));
  };

  double ego_lane_remaining = std::numeric_limits<double>::max();
  double static_ahead_dist = std::numeric_limits<double>::max();
  {
    auto ego_lane_ref_line = ego_lane_id.empty() ? nullptr : frame->FindReferenceLineInfoById(ego_lane_id);
    if (ego_lane_ref_line != nullptr) {
      pnc::SLPoint ego_sl_self;
      if (ego_lane_ref_line->reference_line().XYToSL(ego_xy, &ego_sl_self)) {
        ego_lane_remaining = ego_lane_ref_line->reference_line().length() - ego_sl_self.s();
        if (FLAGS_enable_eudm_gap_static_ahead_relax && !local_blocker.id.empty() && local_blocker.v < 2.0) {
          static_ahead_dist = std::max(local_blocker.longi, 0.0);
        }
      }
    }
  }  
  // 第一路：断头路，自车道剩余长度。
  const double pressure_deadend = FLAGS_enable_eudm_gap_deadend_relax
                                ? linear_pressure(ego_lane_remaining) : 0.0;
  
  // 第二路：自车道前方静止阻挡车（v < 2.0 m/s）。
  const double pressure_static = FLAGS_enable_eudm_gap_static_ahead_relax
                               ? linear_pressure(static_ahead_dist) : 0.0;
  
  // 第三路：离领航车拉开过远，方向与前两路相反（越远越紧急）。
  bool lead_dist_valid = false;
  double lead_ahead_dist = 0.0;
  if (lead_s >= 0.0) {
    SLBoundary ego_step_sl_on_gap;
    const double ego_front_s = ego_target_ref_line->reference_line().GetSLBoundaryFast(ego_step_box, &ego_step_sl_on_gap, ego_s)
                             ? ego_step_sl_on_gap.end_s() : ego_s;
    lead_ahead_dist = std::max(0.0, lead_s - ego_front_s);  // 自车车头到领航车车尾（目标车道坐标系）
    lead_dist_valid = true;
  }
  const double pressure_lead = FLAGS_enable_eudm_gap_lead_ahead_relax && lead_dist_valid
                             ? 1.0 - linear_pressure(lead_ahead_dist) : 0.0;
  
  // 第四路：等待超时。上一帧定稿的 gap 后车非空时，按规划帧戳（bag time）累计等待时长，5 s 起压、10 s 饱和。
  constexpr double kEudmGapWaitStartSec = 5.0;  // s，累计超过此时长才开始起压
  constexpr double kEudmGapWaitFullSec = 10.0;  // s，累计到达此时长压力饱和为 1
  const double wait_stamp = frame->planning_start_time();
  if (wait_stamp != gap_wait_last_stamp_) {
    const double wait_prev = gap_wait_last_stamp_;
    const double wait_dt = wait_stamp - wait_prev;
    const bool wait_prev_blocked = gap_wait_frame_blocked_;
    // 累计条件：上一帧有 gap 后车（改判前的领航后车、改判后的新后车都算）且帧间隔正常（0 < dt < 1 s）；
    // 清零条件：上一帧无 gap 后车（窗口已空出，本就该直接并入）、首帧（wait_prev ≤ 0）、或帧戳倒退/间隔异常（回放重启、自车已并入后 gap 查找早退）。
    if (wait_prev_blocked && wait_prev > 0.0 && wait_dt > 0.0 && wait_dt < 1.0) {
      gap_wait_time_ += wait_dt;
    } else {
      gap_wait_time_ = 0.0;
    }
    gap_wait_last_stamp_ = wait_stamp;
    gap_wait_frame_blocked_ = false;
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] FindGap: WAIT frame_stamp=" << std::to_string(wait_stamp)
            << " prev_stamp=" << std::to_string(wait_prev) << " dt=" << wait_dt
            << " prev_blocked=" << wait_prev_blocked << " wait_s=" << gap_wait_time_;
    }
  }
  const double pressure_wait = FLAGS_enable_eudm_gap_wait_pressure && gap_wait_time_ > kEudmGapWaitStartSec
                             ? std::min(1.0, (gap_wait_time_ - kEudmGapWaitStartSec) / (kEudmGapWaitFullSec - kEudmGapWaitStartSec)) : 0.0;

  // 四路压力取大作为最终 gap_pressure，供 pressure_lambda / reassign_lambda / urgent_cut_in 使用。
  double pressure = std::max(std::max(pressure_deadend, pressure_static), std::max(pressure_lead, pressure_wait));
  if (gap_pressure != nullptr) *gap_pressure = pressure;

  // 与 pressure_lambda 同一算法：自车道越不可行（压力越大），越容易判"追不上加塞车"而改判跟在其后方。
  // lambda ≥ 1，用于放大紧贴阈值与阻挡车可达距离、缩小落后很多阈值。
  // 改判滞回（施密特）：进入用基数 1.0，一旦改判成立保持态用基数 1.2（退出线高于进入线 ≈0.2×紧贴阈值增量），
  // 避免 lead_to_cut_in 在阈值附近逐帧飘时整条轨迹在贴边/并入间来回跳；保持态粘滞（见函数末尾写回），层间/帧间共用。
  constexpr double kEudmGapPressureMaxCutIn = 0.4;  // 压力饱和时的改判倾斜比例（pressure=1）
  constexpr double kEudmGapCutInHoldBase = 1.2;     // 保持态的 lambda 基数（退出需越过更高的紧贴阈值）
  if (lead_rear_id != cut_in_reassess_id_) cut_in_reassess_hold_ = false;  // 换加塞车（含消失）不继承旧车保持态
  const double reassign_lambda = (cut_in_reassess_hold_ ? kEudmGapCutInHoldBase : 1.0) + kEudmGapPressureMaxCutIn * pressure;

  // 加塞车改判 gap front：自车已经追不到加塞车前方的缺口（加赛车紧贴领航 / 自车落后很多 / 自车道前方有慢车压速，且自车整体在加赛车后方）时，
  // 把加塞车作为前车跟在其后方更合理。满足时把 gap front 从领航车改为加塞车，再找加塞车正后方的车辆作为新的gap rear。
  bool cut_in_front_reassigned = false;
  if (FLAGS_enable_eudm_gap_cutin_front_reassign && !lead_id.empty() &&
      lead_s >= 0.0 && !lead_rear_id.empty() && ego_target_ref_line != nullptr) {
    const std::string cut_in_id = lead_rear_id;
    const ObstacleInfo* cut_in_obst = nullptr;
    for (const auto& kv : obstacle_groups_) {
      for (const auto& obs : kv.second) {
        if (obs.obst_id == cut_in_id && !obs.is_ego) {
          cut_in_obst = &obs;
          break;
        }
      }
      if (cut_in_obst != nullptr) break;
    }
    if (cut_in_obst != nullptr) {
      // 条件 A：加塞车确实紧贴领航车后方（领航车 start_s - 加塞车 end_s < 阈值，且加塞车速不比领航车慢很多）。
      SLBoundary cut_in_sl_on_target;
      if (!ego_target_ref_line->reference_line().GetSLBoundaryFast(cut_in_obst->bounding_box, &cut_in_sl_on_target)) {
        cut_in_sl_on_target = cut_in_obst->sl_boundary;
      }
      const double lead_to_cut_in = lead_s - cut_in_sl_on_target.end_s();
      const double lead_v = LeadVehicle::Instance()->speed();
      // 紧贴判定：所需间距 = 自车长度 +〔基准距离（2m）+ 0.5s × 加塞车速 + 2s × 间隙拉开速率（加塞车速差 − 领航）〕× reassign_lambda。
      const double tight_gap_needed = ego_step_box.length() + (2.0 + 0.5 * cut_in_obst->pt.v() +
                                      2.0 * std::max(0.0, cut_in_obst->pt.v() - lead_v)) * reassign_lambda;
      const bool cut_in_behind_lead = lead_to_cut_in > -1.0 && lead_to_cut_in < tight_gap_needed;

      // 条件 B：自车比加塞车落后很多且追不动（落后距离超过追赶能力折算后的阈值）。
      SLBoundary ego_box_sl_on_target;
      double ego_to_cut_in = std::numeric_limits<double>::max();
      const bool ego_on_target_ok =
          ego_target_ref_line->reference_line().GetSLBoundaryFast(ego_step_box, &ego_box_sl_on_target, ego_s);
      if (ego_on_target_ok) { 
        ego_to_cut_in = cut_in_sl_on_target.end_s() - ego_box_sl_on_target.start_s(); 
      }
      // 落后很多判定：所需间距 = 自车全长 + 加塞车全长（即加塞车整体越过自车车头）+ 〔基准距离（5m）+ 1s × 自车车速
      // + 2s × 追赶能力（自车 − 加塞车速差）〕/ reassign_lambda。自车长/间距均取 ego_step_box，与上面的 ego_to_cut_in 同盒同时间基。
      const double far_behind_needed = ego_step_box.length() + cut_in_obst->length + (5.0 + plannig_start_point_.v() +
                                       2.0 * std::max(0.0, plannig_start_point_.v() - cut_in_obst->pt.v())) / reassign_lambda;
      const bool far_behind_cut_in = ego_to_cut_in > far_behind_needed;

      // 条件 C：自车车道前方不远处有阻挡慢车，且它比加塞车还慢（自车被它压制、快不起来，贴边追不上加塞车）。
      double ego_lane_slow_v = -1.0;  // 负 = 无阻挡（GapCutInCatchUpInfeasible 接口约定）
      double ego_lane_slow_longi = 0.0;
      std::string slow_id;
      // 阻挡车可达距离：〔基准距离（10m）+ 1s × 自车车速 + 2s × 追赶能力（自车 − 阻挡车速差）〕× reassign_lambda，
      // 再与自车车头到领航车车尾的距离取大（阻挡车比领航车更远时它决定不了自车能否追上加塞车）。
      double slow_blocker_reach = reassign_lambda * (10.0 + plannig_start_point_.v() +
                                  2.0 * std::max(0.0, plannig_start_point_.v() - local_blocker.v));
      if (ego_on_target_ok) {
        slow_blocker_reach = std::max(slow_blocker_reach, lead_s - ego_box_sl_on_target.end_s());
      }
      if (!local_blocker.id.empty() && local_blocker.longi <= slow_blocker_reach && 
          local_blocker.v < plannig_start_point_.v() && local_blocker.v < cut_in_obst->pt.v() * 0.9) {
        slow_id = local_blocker.id;
        ego_lane_slow_v = local_blocker.v;
        ego_lane_slow_longi = local_blocker.longi;
      }

      // 位置前提：自车整体位于加赛车后方（加赛车 start_s 越过自车 end_s，两盒纵向不重叠）。
      // ego_to_cut_in 量的是“自车后缘 → 加赛车前缘”，故等价阈值 = 自车全长 + 加赛车全长。
      const double ego_behind_needed = ego_step_box.length() + cut_in_obst->length;
      const bool ego_behind_cut_in = ego_to_cut_in > ego_behind_needed;

      // 改判触发：A / B / C 满足其一即可（不再有“必须紧贴领航”的总前提）。
      const bool reassign_a = cut_in_behind_lead && ego_behind_cut_in;       // 加赛车紧贴领航后方且自车在其后方
      const bool reassign_b = far_behind_cut_in;                             // 自车落后加赛车很多（本身已蕴含在其后方）
      const bool reassign_c = !slow_id.empty() && ego_behind_cut_in;         // 自车道前方有阻挡慢车压速且自车在其后方
      bool cut_in_reassign_hit = reassign_a || reassign_b || reassign_c;

      // 追及判定 flag 开启时再复核一道：剩余仿真时间内自车（考虑自车车道前方慢车压速）能追到与加塞车并排，就不放弃加塞车前方的缺口。
      if (cut_in_reassign_hit && FLAGS_enable_eudm_gap_catchup_gate) {
        // 剩余仿真时间 = 整个动作序列结束时刻 − 当前仿真时刻。
        const double catchup_remaining = std::max(0.0, sim_horizon_end_time_ - ego_step_pt.relative_time());
        const double catchup_block_v = !slow_id.empty() ? ego_lane_slow_v : -1.0;
        const double catchup_block_dist = !slow_id.empty() ? ego_lane_slow_longi : 0.0;
        const double catchup_gap_now = ego_on_target_ok ? std::max(0.0, ego_to_cut_in) : 0.0;
        cut_in_reassign_hit = GapCutInCatchUpInfeasible(*cut_in_obst, catchup_gap_now, far_behind_needed, 
                                                        ego_step_pt.v(), catchup_remaining, catchup_block_v, 
                                                        catchup_block_dist, scenario);
      }

      if (cut_in_reassign_hit) {
        // A split semi-trailer: the bound trailer is the real rear of the cut-in, so it
        // becomes the gap front (L4-45399)
        std::string front_id = cut_in_id;
        double front_start_s = cut_in_sl_on_target.start_s();
        for (const auto& kv : obstacle_groups_) {
          for (const auto& obs : kv.second) {
            if (obs.is_ego || !obs.is_truck_trailer_pair || obs.truck_trailer_leading_id != cut_in_id) continue;
            SLBoundary trailer_sl;
            if (!ego_target_ref_line->reference_line().GetSLBoundaryFast(obs.bounding_box, &trailer_sl)) continue;
            front_id = obs.obst_id;
            front_start_s = trailer_sl.start_s();
            break;
          }
          if (front_id != cut_in_id) break;
        }
        // 在目标车道组里找加塞车后方（end_s 最大且 < 加塞车 start_s）的车辆作为新的 gap rear。
        std::string new_rear_id;
        double new_rear_s = -std::numeric_limits<double>::max();
        const auto tg_it = obstacle_groups_.find(target_lane_id_val);
        if (tg_it != obstacle_groups_.end()) {
          for (const auto& obs : tg_it->second) {
            if (obs.is_ego) continue;
            if (obs.obst_id == cut_in_id || obs.obst_id == front_id || obs.obst_id == lead_id) continue;
            if (skip_gap_ids.count(obs.obst_id)) continue;
            const double s = obs.sl_boundary.end_s();
            if (s < front_start_s && s > new_rear_s) {
              new_rear_s = s;
              new_rear_id = obs.obst_id;
            }
          }
        }
        *gap_front_id = front_id;
        gap_rear_id->clear();
        if (!new_rear_id.empty()) *gap_rear_id = new_rear_id;
        cut_in_front_reassigned = true;
        // 改判结论 + 判据实测/阈值成对：A 紧贴（l2ci<tight）、B 落后很多（e2ci>far）、C 前方慢车（slow 非空）、三支共用的位置前提 behind（e2ci>自车长+车长）。
        AINFO << "[EUDM/ForwardSim] FindGap: CUTIN_FRONT_REASSIGN front " << lead_id << " -> " << cut_in_id
              << " gap_front=" << front_id << " new_rear=" << (new_rear_id.empty() ? "none" : new_rear_id)
              << " | A l2ci=" << lead_to_cut_in << "<" << tight_gap_needed
              << " | B e2ci=" << ego_to_cut_in << ">" << far_behind_needed
              << " | behind e2ci=" << ego_to_cut_in << ">" << ego_behind_needed
              << " | slow=" << (slow_id.empty() ? "none" : slow_id)
              << " | ci_v=" << cut_in_obst->pt.v() << " lead_v=" << lead_v
              << " p=" << pressure << " lean=" << reassign_lambda;
      }
    }
  }

  // 保持态只置位、不随单次评估失败清零：一帧内三层依次评估，第 2/3 层用的是推演后的位姿（并入候选已跨线，阻挡车查不到、压力归 0），
  // 若跟着写回 false 就把第 1 层刚建立的保持态抹掉，滞回永远只作用在不需要它的深层。清除只靠上面换加塞车/加塞车消失。
  if (cut_in_front_reassigned) cut_in_reassess_hold_ = true;
  cut_in_reassess_id_ = lead_rear_id;

  if (cut_in_front_reassigned) {
    // 已改判为以加塞车为 gap front，保留上面的 gap_front/gap_rear，不再走默认分派（否则 gap_front 会被重新写回领航车）。
  } else if (!lead_id.empty()) {
    // Gap front defaults to the lead vehicle, regardless of whether the target lane has an obstacle group.
    *gap_front_id = lead_id;
    if (!lead_rear_id.empty()) *gap_rear_id = lead_rear_id;
  } else if (has_gap_obst_group) {
    // No lead vehicle: fall back to the vehicles on the target lane.
    const auto& obst_group = it->second;
    if (front_idx >= 0) *gap_front_id = obst_group[front_idx].obst_id;
    if (rear_idx >= 0) *gap_rear_id = obst_group[rear_idx].obst_id;
  }

  // 第四路帧标志：本帧定稿的 gap 后车非空即计为阻塞帧（在分派之后读，改判前的领航后车与改判后的新后车同等对待）。
  if (!gap_rear_id->empty()) {
    gap_wait_frame_blocked_ = true;
  }

  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] FindGap: RESULT lane=" << target_lane_id_val
          << " front=" << (gap_front_id->empty() ? "none" : *gap_front_id)
          << " rear=" << (gap_rear_id->empty() ? "none" : *gap_rear_id)
          << " pressure=" << pressure << " p_dead=" << pressure_deadend << " p_static=" << pressure_static
          << " p_lead=" << pressure_lead << " p_wait=" << pressure_wait << " wait_s=" << gap_wait_time_
          << " ego_lane_remaining=" << ego_lane_remaining << " static_ahead=" << static_ahead_dist
          << " lead_ahead=" << (lead_dist_valid ? std::to_string(lead_ahead_dist) : "none");
  }
}

std::string ForwardSimulation::FindEgoLaneBlockingVehicle(Frame* const frame, const pnc::Box2d& ego_box, const std::string& ego_lane_id,
                                                          const std::string& lead_id, double* out_speed, double* out_longi) {
  if (out_speed != nullptr) *out_speed = 0.0;
  if (out_longi != nullptr) *out_longi = std::numeric_limits<double>::max();
  if (ego_lane_id.empty()) return "";
  auto ego_lane_ref = frame->FindReferenceLineInfoById(ego_lane_id);
  if (ego_lane_ref == nullptr) return "";

  // 自车在自车道上的横向/纵向范围，用作“同车道走廊”与纵向间隙基准。
  SLBoundary ego_sl_on_lane;
  if (!ego_lane_ref->reference_line().GetSLBoundaryFast(ego_box, &ego_sl_on_lane)) return "";

  // 前方影响距离上限随自车车速放大（恒值兜底 + 行程折算），覆盖静止压力 d_soft（100 m）；
  const double ego_speed = plannig_start_point_.v();
  const double max_ahead_dist = std::max(100.0, 6.0 * ego_speed);  // m
  const auto group_it = obstacle_groups_.find(ego_lane_id);
  if (group_it == obstacle_groups_.end()) return "";

  std::string blocker_id;
  double min_longi = std::numeric_limits<double>::max();
  double blocker_v = 0.0;
  for (const auto& obs : group_it->second) {
    if (obs.is_ego) continue;
    if (obs.sub_type == pnc::PerceptionObstacle::ST_PEDESTRIAN ||
        obs.sub_type == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
        obs.sub_type == pnc::PerceptionObstacle::ST_OTHER_CONE) {
      continue;
    }
    if (!lead_id.empty() && obs.obst_id == lead_id) continue;
    // 只要求纵向在前（IsObstacleAhead）：“同车道”的横向语义由下面的自车道走廊判定承担。
    if (!IsObstacleAhead(ego_box, obs.bounding_box)) continue;
    // 比自车快 2 m/s 以上的车会自己拉开车距，不会压住自车速度，不算阻挡车。
    if (obs.pt.v() >= ego_speed + 2.0) continue;
    // 与自车横向走廊重叠（自车道坐标系）。
    SLBoundary obs_sl_on_lane;
    if (!ego_lane_ref->reference_line().GetSLBoundaryFast(obs.bounding_box, &obs_sl_on_lane)) continue;
    if (obs_sl_on_lane.end_l() < ego_sl_on_lane.start_l() - 0.5 ||
        obs_sl_on_lane.start_l() > ego_sl_on_lane.end_l() + 0.5) {
      continue;
    }
    const double longi = obs_sl_on_lane.start_s() - ego_sl_on_lane.end_s();
    if (longi > max_ahead_dist) continue;
    if (longi < min_longi) {
      min_longi = longi;
      blocker_id = obs.obst_id;
      blocker_v = obs.pt.v();
    }
  }
  if (out_speed != nullptr && !blocker_id.empty()) *out_speed = blocker_v;
  if (out_longi != nullptr && !blocker_id.empty()) *out_longi = min_longi;
  return blocker_id;
}

bool ForwardSimulation::GapCutInCatchUpInfeasible(const ObstacleInfo& cut_in_obst, double lag_dist,
                                                  double min_ego_to_cut_in_dist, double ego_v,
                                                  double action_remaining_time, double ego_lane_slow_v,
                                                  double ego_lane_slow_dist, const EudmScenario* const scenario) const {
  // 剩余时间太短不做判定，避免误杀正常博弈。
  if (action_remaining_time < 0.5) return false;
  const double window = action_remaining_time;

  // 加塞车保持初速度匀速前进：取当前仿真速度与初始速度的较大者，避免仿真中被自车压速后低估其逃逸能力。
  double cut_in_v = std::max(cut_in_obst.pt.v(), cut_in_obst.init_v);

  // 自车实际快不起来，用前瞻仿真轨迹的当前能力速度；否则按起点速度 + 舒适加速度上限冲刺估计。
  double ego_forward_v = ego_v;
  const int traj_size = scenario->ego_trajectory_size();
  const double t_now = scenario->ego_trajectory(traj_size - 1).relative_time();
  for (int i = 0; i < traj_size; ++i) {
    const auto& pt = scenario->ego_trajectory(i);
    if (pt.relative_time() > t_now + 2.0) break;
    if (pt.v() > ego_forward_v) ego_forward_v = pt.v();
  }
  const double ego_cap_acc = FLAGS_comfortable_longitudinal_acceleration_upper_bound;

  // 运动学估计（窗口内终点位置比较）： 1) 自车以前瞻速度 + 舒适加速度上限推进：ego_free = v0·w + 0.5·a·w²；
  // 若自车道前方有阻挡慢车（ego_lane_slow_v >= 0），慢车按其当前速度推进，自车终点位置被限制在“慢车终点位置 − 安全距离”以内；
  // 2) 加塞车保持速度推进：终点位置 cutin_final = lag_dist + cut_in_v·w。
  // 3) 窗口结束时与加塞车的剩余距离 final_gap = cutin_final − ego_pos（车头-车头）。 判为可追上（任一）：a. 明显缩短； b. 绝对贴近
  const double ego_free = ego_forward_v * window + 0.5 * std::max(0.0, ego_cap_acc) * window * window;
  constexpr double kEgoSlowSafeGap = 3.0;  // m，自车被慢车压速时的跟车间距
  constexpr double kCatchUpCloseRatio = 0.3;  // “明显缩短距离”比例
  constexpr double kCatchUpRefWindow = 6.0;  // s，参考满时域
  double ego_pos = ego_free;
  double slow_final = 0.0;
  if (ego_lane_slow_v >= 0.0) {
    slow_final = std::max(0.0, ego_lane_slow_dist) + ego_lane_slow_v * window;
    ego_pos = std::min(ego_free, std::max(0.0, slow_final - kEgoSlowSafeGap));
  }
  const double cut_in_dist = cut_in_v * window;
  const double cutin_final = lag_dist + cut_in_dist;
  const double final_gap = cutin_final - ego_pos;
  const double window_frac = std::min(window / kCatchUpRefWindow, 1.0);
  const bool gap_closed = final_gap <= lag_dist * kCatchUpCloseRatio;
  const bool close_enough = final_gap <= min_ego_to_cut_in_dist * kCatchUpCloseRatio * window_frac;
  const bool can_catch_up = gap_closed || close_enough;

  if (!can_catch_up) {
    AINFO << "[EUDM/ForwardSim] GapCutInCatchUpInfeasible: cut_in=" << cut_in_obst.obst_id
          << " window=" << window << " min_final_dist=" << min_ego_to_cut_in_dist
          << " lag_dist=" << lag_dist << " final_gap=" << final_gap;
  }
  return !can_catch_up;
}

void ForwardSimulation::ApplyGapBasedPlanning(const std::string& gap_front_id, const std::string& gap_rear_id,
                                              const std::string& gap_lane_id, const std::vector<pnc::PathPoint>& target_path,
                                              const State& init_state, const std::shared_ptr<ReferenceLineInfo>& target_ref_line,
                                              const DcpAction& action, EudmScenario* const scenario, Frame* const frame,
                                              const std::vector<pnc::PathPoint>** path_ptr, double* lat_track_offset,
                                              double gap_pressure) {
  *path_ptr = &target_path;

  // 不做横向贴边时的统一出口：跨步保持的 offset 与出参一起清零。
  auto clear_lat_offset = [lat_track_offset]() {
    lat_track_offset_ = 0.0;
    if (lat_track_offset != nullptr) { *lat_track_offset = 0.0; }
  };

  // 横向动作交给代价打分：关闭贴边时 offset 恒为 0（含清除跨步保持），PF 候选即真实并入轨迹，与 LK 由 cost 比较择优。
  if (!FLAGS_enable_eudm_gap_lateral) {
    clear_lat_offset();
    return;
  }

  const std::string ego_lane_id = FindEgoLaneId(frame, pnc::Vec2d(init_state(0), init_state(1)));
  auto ego_lane_ref_line = ego_lane_id.empty() ? nullptr : frame->FindReferenceLineInfoById(ego_lane_id);
  const std::string target_lane_id = gap_lane_id.empty() ? lead_vehicle_target_lane_id_ : gap_lane_id;
  auto target_lane_ref_line = target_lane_id.empty() ? nullptr
                            : frame->FindReferenceLineInfoById(target_lane_id);
  auto lead_lane_ref_line = lead_vehicle_target_lane_id_.empty() ? nullptr
                          : frame->FindReferenceLineInfoById(lead_vehicle_target_lane_id_);

  // 无需横向贴边的四种情形：领航车所在车道为右转道；自车已在目标车道（同车道或拓扑重叠，不存在“并入”）；
  //                     目标车道参考线不在本帧；gap 前后车都没有（无可博弈对象）。
  const bool lead_on_right_turn_lane = lead_lane_ref_line != nullptr &&
                                       lead_lane_ref_line->reference_line().is_right_turn_lane();
  const bool ego_on_target_lane = !ego_lane_id.empty() && (ego_lane_id == target_lane_id ||
                                  RoadTopologyHelper::Instance()->IsOverlap(ego_lane_id, target_lane_id));
  const bool no_target_lane_ref_line = target_lane_ref_line == nullptr;
  const bool no_gap_vehicles = gap_front_id.empty() && gap_rear_id.empty();
  if (lead_on_right_turn_lane || ego_on_target_lane || no_target_lane_ref_line || no_gap_vehicles) {
    clear_lat_offset();
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] ApplyGap: skip gap offset, lead_right_turn=" << lead_on_right_turn_lane
            << " ego_on_target_lane=" << ego_on_target_lane
            << " no_target_lane_ref_line=" << no_target_lane_ref_line
            << " no_gap_vehicles=" << no_gap_vehicles;
    }
    return;
  }

  pnc::SLPoint ego_sl;
  if (!target_lane_ref_line->reference_line().XYToSL(pnc::Vec2d(init_state(0), init_state(1)), &ego_sl)) return;
  if (ego_sl.s() < 0.0) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] ApplyGap: ego before start of lane " << target_lane_id << ", s=" << ego_sl.s();
    }
    return;
  }

  // 决定变道就越来越坚决，避免后车逼近时把已越线的自车整段拽回原车道，变道坚决度（merge progress）：自车偏离原车道中心的量 / 原车道半宽。
  double merge_progress = 0.0;
  {
    const double merge_target_half = target_lane_ref_line->reference_line().lane_width() * 0.5;
    const double merge_own_half = ego_lane_ref_line != nullptr
                                ? ego_lane_ref_line->reference_line().lane_width() * 0.5 : 3.75 / 2.0;
    const double own_center_l = merge_target_half + merge_own_half;  // 自车在本车道中心时的 |l|
    if (merge_own_half > pnc::kMathEpsilon) {
      merge_progress = std::min(1.0, std::max(0.0, (own_center_l - std::fabs(ego_sl.l())) / merge_own_half));
    }
  }

  // gap_pressure 由 FindGapVehicles 每动作算好后传入（与 gap 车辆同一刷新粒度），本函数只用它换算放宽量。
  constexpr double kEudmGapPressureMaxRelax = 0.4;  // 压力饱和时的放宽比例（gap_pressure=1）
  constexpr double kEudmGapMergeMaxRelax = 0.4;   // 并入进度放宽的最大比例（merge_progress=1 即中心越线时取满）
  constexpr double kEudmGapMergeUrgent = 0.5;   // 达到此并入进度（偏离原车道中心半个自车道宽）即视同紧急并入（绕过 offset 跨步保持，每步复判）
  constexpr double kEudmGapPressureUrgent = 0.3;  // 纵向压力达此饱和度才视同紧急并入；低于它只按压力放宽 gap 阈值，不绕过 offset 跨步保持
  const double pressure_lambda = 1.0 - kEudmGapPressureMaxRelax * gap_pressure;
  const double merge_lambda = 1.0 - kEudmGapMergeMaxRelax * merge_progress;
  // 紧急并入（urgent cut-in）：断头路 / 前方静止阻挡车 / 离领航车过远三路压力之一达到 kEudmGapPressureUrgent，或横向进度已达 kEudmGapMergeUrgent
  const bool urgent_cut_in = gap_pressure >= kEudmGapPressureUrgent || merge_progress >= kEudmGapMergeUrgent;

  // 贴边 offset 每层算一次：本动作层 step0 的完整复判结果（无论 0/非0）被后续 9 个仿真步沿用，
  // 下个动作层的 step0 才重新计算（缓存由 FindGapVehicles 每层复位）。
  if (gap_step0_cache_valid_) {
    lat_track_offset_ = gap_step0_offset_;
    if (lat_track_offset_ != 0.0) {
      *path_ptr = &target_lane_ref_line->reference_line().reference_points();
    }
    return;
  }

  // 层间 λ 偏置：第 1 层 step0 判“进不去、贴边等待”（非0）且**本层**不紧急 → 层 2/3 判据更严（所需余量整体 ×1.1，λ 可超 1）；
  // 第 1 层判“可切入”（0） → 层 2/3 更宽松（所需余量 ×0.9，更容易并入）；层 1 自身及其之前无偏置。
  // 紧急豁免用各层自己算出的 urgent_cut_in（推演位姿下的本层压力/进度），不沿用层 1 的紧急态。
  double gap_lambda = pressure_lambda * merge_lambda;
  if (gap_layer1_valid_ && gap_layer_idx_ > 1) {
    constexpr double kEudmGapLayerStrict = 1.1;  // 所需 gap 尺寸再 ×1.1（不设封顶）
    constexpr double kEudmGapLayerLoose  = 0.9;  // 所需 gap 尺寸再 ×0.9
    if (gap_layer1_offset_ != 0.0 && !urgent_cut_in) {
      gap_lambda *= kEudmGapLayerStrict;
    } else if (gap_layer1_offset_ == 0.0) {
      gap_lambda *= kEudmGapLayerLoose;
    }
  }

  pnc::SLPoint ego_sl_platoon;
  bool acquire_platoon_ref_line = true;
  if (LeadVehicle::Instance()->is_valided() && action.lat_action() == EudmLatAction::PLATOON_FOLLOWING) {
    auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
    if (!platoon_ref_line->reference_line().XYToSL(pnc::Vec2d(init_state(0), init_state(1)), &ego_sl_platoon)) {
     acquire_platoon_ref_line = false;
    }
  } else { acquire_platoon_ref_line = false; }

  // Look up gap vehicles by ID across ALL obstacle groups (may be on a different lane from the ego).
  // Track which lane each is in so that SL values used in gap calculations can be projected onto the target lane
  // reference line if needed.
  const ObstacleInfo* front_obst = nullptr;
  const ObstacleInfo* rear_obst = nullptr;
  std::string rear_obst_lane_id;
  for (const auto& kv : obstacle_groups_) {
    for (const auto& obs : kv.second) {
      if (!gap_front_id.empty() && obs.obst_id == gap_front_id) {
        front_obst = &obs;
      }
      if (!gap_rear_id.empty() && obs.obst_id == gap_rear_id) {
        rear_obst = &obs;
        rear_obst_lane_id = kv.first;
      }
    }
  }

  // If rear_obst is on a different lane from the target lane, project its bounding box onto target_lane_ref_line to
  // get SL values in the target lane's coordinate system.
  SLBoundary rear_obst_sl_on_target;
  SLBoundary rear_obst_init_sl_on_target;
  bool rear_obst_on_different_lane = false;
  if (rear_obst != nullptr && !rear_obst_lane_id.empty() && rear_obst_lane_id != target_lane_id) {
    if (target_lane_ref_line->reference_line().GetSLBoundaryFast(rear_obst->bounding_box, &rear_obst_sl_on_target) &&
        target_lane_ref_line->reference_line().GetSLBoundaryFast(rear_obst->init_box, &rear_obst_init_sl_on_target)) {
      rear_obst_on_different_lane = true;
    }
  }

  const double ego_s = ego_sl.s();
  const double ego_v = init_state(3);
  const double s_dot_pref = scenario->desired_speed();

  // Get ego's SL boundary (start_s, end_s) on the target lane
  pnc::PathPoint ego_pp;
  ego_pp.set_x(init_state(0));
  ego_pp.set_y(init_state(1));
  ego_pp.set_theta(init_state(2));
  pnc::Box2d ego_box = pnc::TruckStateProvider::is_trailer_jointed()
                     ? pnc::TruckHelper::TractorTrailerBox(ego_pp) : pnc::TruckHelper::TractorBox(ego_pp);
  SLBoundary ego_sl_boundary;
  double ego_start_s = ego_sl.s();
  double ego_end_s = ego_sl.s();
  if (target_lane_ref_line->reference_line().GetSLBoundaryFast(ego_box, &ego_sl_boundary, ego_s)) {
    ego_start_s = ego_sl_boundary.start_s();
    ego_end_s = ego_sl_boundary.end_s();
  }

  // 后车在目标道坐标系上的投影盒（跨道后车用其投影，否则用本车道盒）：无后车时为 nullptr，所有使用处均先判空。
  const SLBoundary* rear_sl = nullptr;
  double s_r = -std::numeric_limits<double>::max();
  double s_dot_r = 0.0;
  if (rear_obst) {
    rear_sl = rear_obst_on_different_lane ? &rear_obst_sl_on_target : &rear_obst->sl_boundary;
    s_r = rear_sl->end_s();
    s_dot_r = rear_obst->pt.v();
  }

  double s_f = std::numeric_limits<double>::max();
  double s_dot_f = std::numeric_limits<double>::max();
  if (front_obst) {
    s_f = front_obst->sl_boundary.start_s();
    s_dot_f = front_obst->pt.v();
  }

  constexpr double s_min = 5.0;
  constexpr double Tr_safe = 0.5;
  // Rear gap headway on the rear vehicle's own speed, so the gap grows with speed.
  constexpr double Tr_headway = 0.3;
  constexpr double Tf_safe = 0.8;
  constexpr double T_ttc = 0.8;
  constexpr double eps = 2;
  constexpr double eps_l = 0.1;

  // For lane change actions, also check gap feasibility
  bool is_lane_change = (action.lat_action() == EudmLatAction::LANE_CHANGE_LEFT || 
                         action.lat_action() == EudmLatAction::LANE_CHANGE_RIGHT ||
                         (action.lat_action() == EudmLatAction::PLATOON_FOLLOWING && acquire_platoon_ref_line));
  //AINFO << "[EUDM/ForwardSim] ApplyGap: is_lane_change = " << is_lane_change;
  if (is_lane_change) {
    double v_rel = s_dot_r - ego_v;
    v_rel = std::max(v_rel, -5.0);
    // Get rear obstacle's first trajectory point speed from key_obstacles
    double rear_init_v = 0.0;
    double rear_init_end_s = 0.0;
    for (int ki = 0; ki < scenario->key_obstacles_size(); ++ki) {
      const auto& key_obs = scenario->key_obstacles(ki);
      if (key_obs.id() == gap_rear_id && key_obs.trajectory_size() > 0) {
        rear_init_v = key_obs.trajectory(0).v();
        if (rear_obst != nullptr) {
          rear_init_end_s = rear_obst_on_different_lane
                          ? rear_obst_init_sl_on_target.end_s() : rear_obst->init_sl_boundary.end_s();
        }
        break;
      }
    }
    double init_speed_error = rear_init_v - plannig_start_point_.v();
    double init_pos_error = 0.0;
    {
      // Build ego box from the real ego pose (tractor rear axle) and project onto the target reference line to get its start_s.
      pnc::Box2d ego_box = pnc::TruckStateProvider::is_trailer_jointed()
                         ? pnc::TruckHelper::TractorTrailerBox(plannig_start_point_.path_point())
                         : pnc::TruckHelper::TractorBox(plannig_start_point_.path_point());
      // pnc::PathPoint ego_pp_start;
      // ego_pp_start.set_x(pnc::TruckStateProvider::tractor_x());
      // ego_pp_start.set_y(pnc::TruckStateProvider::tractor_y());
      // ego_pp_start.set_theta(pnc::TruckStateProvider::tractor_heading());
      // pnc::Box2d ego_box = pnc::TruckStateProvider::is_trailer_jointed()
      //                    ? pnc::TruckHelper::TractorTrailerBox(ego_pp_start)
      //                    : pnc::TruckHelper::TractorBox(ego_pp_start);
      SLBoundary ego_sl_on_target;
      if (target_lane_ref_line->reference_line().GetSLBoundaryFast(ego_box, &ego_sl_on_target)) {
        init_pos_error = ego_sl_on_target.start_s() - rear_init_end_s;
      }
    }
    // 以下"所需尺寸"统一乘 gap_lambda：断头压力越大，允许的插入 gap 越小。
    double s_safe_init = 0.0;
    const double s_safe_base = gap_lambda * (s_min + Tr_headway * rear_init_v + Tr_safe * init_speed_error);
    if (rear_init_v <= 0.1) {
      s_safe_init = std::max(s_safe_base, gap_lambda * s_min / 2);
    } else {
      s_safe_init = std::max(s_safe_base, gap_lambda * s_min * 0.8);
    }

    double s_tr = 0.0;
    const double s_tr_base = s_r + gap_lambda * (s_min + Tr_headway * s_dot_r + Tr_safe * v_rel);
    if (s_dot_r <= 0.1) {
      s_tr = std::max(s_tr_base, s_r + gap_lambda * s_min / 2);
    } else {
      s_tr = std::max(s_tr_base, s_r + gap_lambda * s_min * 0.8);
    }
    double s_tf = s_f - gap_lambda * Tf_safe * ego_v;

    double ego_length = pnc::TruckConfigProvider::GetConfig().tractor_config().length();
    if (pnc::TruckStateProvider::is_trailer_jointed()) { 
      ego_length += pnc::TruckConfigProvider::GetConfig().trailer_config().length(); 
    }
    double ego_width = pnc::TruckConfigProvider::GetConfig().tractor_config().width();

    bool gap_too_small = (s_f - s_r < ego_length + gap_lambda * eps);
    const bool rear_too_close_and_faster = init_pos_error < 2 * gap_lambda * Tr_safe * init_speed_error && 
                                           init_speed_error > 2;

    // If the ego has already entered the target lane by 0.2m (i.e. lane half width minus the ego's distance to the
    // lane centerline is greater than 0.2m), the lateral track offset is no longer needed.
    double lane_left_width = 0.0;
    double lane_right_width = 0.0;
    double lane_half_width = 0.0;
    double ego_lane_half_width = 0.0;
    lane_half_width = target_lane_ref_line->reference_line().lane_width() * 0.5;
    if (ego_lane_ref_line != nullptr) {
      ego_lane_half_width = ego_lane_ref_line->reference_line().lane_width() * 0.5;
    } else {
      ego_lane_half_width = std::abs(ego_sl.l()) - lane_half_width;
    }

    constexpr double kEnteredLaneOffset = 0.2;
    const bool ego_entered_target_lane = lane_half_width - std::fabs(ego_sl.l()) > kEnteredLaneOffset;

    // Check if rear obstacle's predicted trajectory drifts away from ego's side
    auto rear_obst_drifting_away = [&]() -> bool {
      if (rear_obst == nullptr || rear_obst->prediction_traj.empty()) return false;

      auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
      if (platoon_ref_line == nullptr) return false;

      const auto& ref_points = platoon_ref_line->reference_line().reference_points();
      const double lane_hw = target_lane_ref_line->reference_line().lane_width() * 0.5;

      // Find first point on platoon ref line that projects into target lane
      pnc::SLPoint cross_sl;
      auto cross_it = std::find_if(ref_points.begin(), ref_points.end(), [&](const pnc::PathPoint& pt) { pnc::SLPoint sl;
            if (target_lane_ref_line->reference_line().XYToSL(pnc::Vec2d(pt.x(), pt.y()), &sl) &&
                sl.s() > ego_s && std::fabs(sl.l()) <= lane_hw) {
              cross_sl = sl;
              return true;
            }
            return false;
          });

      // Find obstacle's future position: use cross_time if available, else last point
      const auto& pred_traj = rear_obst->prediction_traj;
      auto obst_it = pred_traj.end();
      double dist_to_cross = -1.0;
      double cross_time = -1.0;

      if (cross_it != ref_points.end() && ego_v > 1) {
        // cross_sl.s() > ego_s is guaranteed by find_if condition
        dist_to_cross = cross_sl.s() - ego_s;
        cross_time = dist_to_cross / ego_v;
        const double target_time = pred_traj.front().relative_time() + cross_time;
        obst_it = std::lower_bound(pred_traj.begin(), pred_traj.end(), target_time, [](const CandidateTrajectoryPoint& pt, double t) {
          return pt.relative_time() < t;
        });
      }
      if (obst_it == pred_traj.end()) { obst_it = std::prev(pred_traj.end()); }

      pnc::SLPoint init_sl_platoon;
      pnc::SLPoint future_sl_platoon;
      bool future_clear_of_ego_lane = false;
      bool drifting_away = false;
      double init_l_platoon = std::numeric_limits<double>::max();
      double future_l_platoon = std::numeric_limits<double>::max();
      const bool platoon_projection_ok =
          platoon_ref_line->reference_line().XYToSL(rear_obst->init_box.center(), &init_sl_platoon) &&
          platoon_ref_line->reference_line().XYToSL(pnc::Vec2d(obst_it->path_point().x(), obst_it->path_point().y()), &future_sl_platoon);
      if (platoon_projection_ok) {
        init_l_platoon = init_sl_platoon.l();
        future_l_platoon = future_sl_platoon.l();
        const double ego_half_width = pnc::TruckConfigProvider::GetConfig().tractor_config().width() * 0.5;
        const double obst_half_width = rear_obst->width * 0.5;
        constexpr double kEgoLaneClearance = 1.0;  // m
        constexpr double kLateralDriftThreshold = 2.0;  // m
        const double lc_side = ego_sl.l() >= 0.0 ? -1.0 : 1.0;
        future_clear_of_ego_lane = lc_side * future_l_platoon > ego_half_width + obst_half_width + kEgoLaneClearance;
        drifting_away = lc_side * (future_l_platoon - init_l_platoon) > kLateralDriftThreshold;
      }
      const bool result = future_clear_of_ego_lane || drifting_away;

      return result;
    };

    // Determine whether rear_obst is longitudinally ahead of ego.
    const bool rear_obst_ahead = rear_sl != nullptr && rear_sl->end_s() > ego_start_s;
    const double lat_offset_large = rear_obst_ahead ? (ego_sl.l() > 0 ? 1.0 : -1.0) * (lane_half_width + ego_lane_half_width - 0.2)
                                                    : (ego_sl.l() > 0 ? 1.0 : -1.0) * (lane_half_width + ego_width / 2 + 0.2);
    const double lat_offset_small = rear_obst_ahead ? (ego_sl.l() > 0 ? 1.0 : -1.0) * (lane_half_width + ego_lane_half_width - 0.4)
                                                    : (ego_sl.l() > 0 ? 1.0 : -1.0) * (lane_half_width + ego_width / 2);
    // 紧急并入时即使 gap 判为不可入，也保持小偏移等待：更贴近目标道，缩短后续并入的横向距离。
    const double lat_offset_hold = urgent_cut_in ? lat_offset_small : lat_offset_large;

    // “不可入”拆成三组，各自只要求自己依赖的车存在（drifting 是后车让行豁免，只与后车组共存）：
    //  front_blocking：自车车头与前车的动态安全距离不足（ego_end_s > s_tf），无后车时也要拦（改判后新 front 正在超自车的场景）；
    //  rear_blocking：后车动态间距不足（s_tr 超过自车后缘），或初始快照贴近且更快 / 初始间距不够；
    //  gap_blocking：前后车之间的洞放不下自车（gap_too_small），两边都要有。
    const bool front_blocking = front_obst != nullptr && ego_end_s > s_tf;
    // A faster rear vehicle still inside the target lane and already too close will
    // pass alongside during the merge; a far predicted point drifting away must not
    // exempt it (L4-45399)
    bool rear_close_in_target = false;
    if (rear_obst != nullptr && init_pos_error < s_safe_init && init_speed_error > 0.0) {
      pnc::SLPoint rear_init_sl;
      rear_close_in_target =
          target_lane_ref_line->reference_line().XYToSL(rear_obst->init_box.center(), &rear_init_sl) &&
          std::fabs(rear_init_sl.l()) < lane_half_width;
    }
    const bool rear_guard = rear_obst != nullptr && (rear_close_in_target || !rear_obst_drifting_away());
    const bool rear_blocking = rear_guard && (s_tr > ego_start_s || rear_too_close_and_faster || init_pos_error < s_safe_init);
    const bool gap_blocking = rear_guard && front_obst != nullptr && gap_too_small;

    // 后车的“侧后方余量”：后车盒整体位于自车盒左/右侧（含 eps_l 容差）且纵向已在自车后缘之后时，取该横向间隙；其余情形为 0。
    double rear_behind_clearance = 0.0;
    if (rear_guard && rear_sl != nullptr && ego_start_s > s_r) {
      if (rear_sl->start_l() - eps_l > ego_sl_boundary.end_l() && ego_sl_boundary.end_l() < 0) {
        rear_behind_clearance = rear_sl->start_l() - ego_sl_boundary.end_l();
      } else if (rear_sl->end_l() + eps_l < ego_sl_boundary.start_l() && ego_sl_boundary.start_l() > 0) {
        rear_behind_clearance = ego_sl_boundary.start_l() - rear_sl->end_l();
      }
    }

    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] ApplyGap: CONDS entered=" << ego_entered_target_lane
            << " F=" << front_blocking << " R=" << rear_blocking << " G=" << gap_blocking
            << " | s_f=" << s_f << " s_tf=" << s_tf << " ego[" << ego_start_s << "," << ego_end_s << "]"
            << " s_r=" << s_r << " s_tr=" << s_tr << " ipe=" << init_pos_error
            << " v=" << ego_v << " lam=" << gap_lambda << " rbc=" << rear_behind_clearance
            << " | front=" << (front_obst != nullptr) << " too_close=" << (ego_end_s > s_tf)
            << " rear=" << (rear_obst != nullptr) << " drifting=" << rear_obst_drifting_away()
            << " close_in_target=" << rear_close_in_target
            << " too_near=" << (s_tr > ego_start_s)
            << " close_faster=" << rear_too_close_and_faster << " init_close=" << (init_pos_error < s_safe_init)
            << " narrow=" << gap_too_small;
    }
    if (!ego_entered_target_lane && (front_blocking || rear_blocking || gap_blocking)) {
      // 阻挡：侧后方有横向余量时用“更贴目标道”的小偏移，否则维持贴边等待（hold）。
      *lat_track_offset = rear_behind_clearance > 0.7 ? lat_offset_small : lat_offset_hold;
    } else {
      // gap 判为可入（或已驶入目标道、无后车、后车已驶离）：贴边结束，回目标道中心完成并入。
      *lat_track_offset = 0.0;
    }

    // 本层 step0 结果入缓存供层内后续 9 步沿用；第 1 层结果另存为层 2/3 的 λ 偏置依据。
    gap_step0_cache_valid_ = true;
    gap_step0_offset_ = *lat_track_offset;
    if (gap_layer_idx_ <= 1) {
      gap_layer1_valid_ = true;
      gap_layer1_offset_ = *lat_track_offset;
    }

    // If lat_track_offset is assigned (non-zero), switch the follow path to the target lane's reference line so that
    // the lateral controller tracks the target lane center instead of the action's original reference line.
    if (lat_track_offset != nullptr && *lat_track_offset != 0.0) {
      *path_ptr = &target_lane_ref_line->reference_line().reference_points();
    }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] ApplyGap: lat_track_offset="
            << (lat_track_offset != nullptr ? *lat_track_offset : 0.0) << " lane_half_width=" << lane_half_width
            << " ego_lane_half_width=" << ego_lane_half_width << " [EUDM/ForwardSim] ApplyGap: ego_s=" << ego_sl.l()
            << " pressure=" << gap_pressure << " merge_progress=" << merge_progress << " lambda=" << gap_lambda;
    }
  }
}
}  // namespace planning
}  // namespace deepway
