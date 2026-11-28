/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// ForwardSimulation 的前车/领航搜索部分，从 forward_simulation.cc 拆分而来： FindEgosLeadingVehicle（ego 前车搜索，含跨车道加塞判定）、
// FindLeadVehicleOnLeaderRefLine（领航参考线上的前车搜索）、 FindNearestLcSideObstacle（变道侧最近社会车辆）、
// FindObstsLeadingVehicle（社会车辆的前车搜索）、 PrecomputeLeadVehicle（领航车 30 步轨迹预计算）、
// ApplyVirtualObstacle（虚拟障碍物并入自车前车）。 成员函数声明仍全部保留在 forward_simulation.h；
// 与主文件共享的 static 成员（obstacle_groups_、plannig_start_point_、
// lead_vehicle_target_lane_id_、lead_precomputed_* 等）的定义保留在 forward_simulation.cc，这里通过头文件声明直接访问，行为与拆分前一致。
// 几何判定（IsObstacleInFront 等）与 FindEgoLaneId 实现在 forward_simulation_util.cc。

#include "tasks/deciders/eudm/forward_simulation/forward_simulation.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "common/logger/logger.h"
#include "common/math/box2d.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/util/coordinate.h"
#include "common/util/truck_helper.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/controller/pure_pursuit.h"
#include "tasks/deciders/eudm/controller/vehicle_model.h"
#include "platoon/lead_vehicle.h"
#include "platoon/platoon_instruction.h"

namespace deepway {
namespace planning {
bool ForwardSimulation::FindEgosLeadingVehicle(Frame* const frame, const CandidateTrajectoryPoint& initial_point,
                                               const std::shared_ptr<ReferenceLineInfo>& target_ref_line,
                                               const DcpAction& action,
                                               std::pair<std::string, LonState>* const leading_vehicle,
                                               EudmScenario* const scenario,
                                               std::pair<std::string, LonState>* const second_leading_vehicle,
                                               const std::string& gap_front_id,
                                               const std::string& gap_rear_id,
                                               const std::vector<pnc::PathPoint>* path_ptr) {
  // 出参先置空（无次近）：后续各路径按需填充；提前 return 的分支保持为空。
  if (second_leading_vehicle != nullptr) {
    second_leading_vehicle->first.clear();
    second_leading_vehicle->second = LonState(1e6, 0.0, 0.0);
  }
  merge_away_excluded_ = false;
  // Build ego bounding box
  pnc::Vec2d ego_xy(initial_point.path_point().x(), initial_point.path_point().y());
  pnc::Box2d ego_box =
      pnc::TruckStateProvider::is_trailer_jointed() ? pnc::TruckHelper::TractorTrailerBox(initial_point.path_point())
                                                    : pnc::TruckHelper::TractorBox(initial_point.path_point());
  // Find ego's nearest reference line, excluding platoon leader's ref line
  std::string ego_lane_id = FindEgoLaneId(frame, ego_xy);
  auto ego_ref_line = frame->FindReferenceLineInfoById(ego_lane_id);
  if (ego_ref_line == nullptr) return false;

  // Check if target reference line heading differs significantly from ego reference line heading (> 40°), using the
  // lead vehicle's position as the projection point.
  if (LeadVehicle::Instance()->is_valided()) {
    pnc::Vec2d lv_xy(LeadVehicle::Instance()->current_path_point().x(), LeadVehicle::Instance()->current_path_point().y());
    pnc::SLPoint target_sl, ego_sl;
    double target_heading = 0.0;
    double ego_heading = 0.0;
    if (target_ref_line->reference_line().XYToSL(lv_xy, &target_sl)) {
      target_heading = target_ref_line->reference_line().GetReferencePoint(target_sl.s()).theta();
    }
    if (ego_ref_line->reference_line().XYToSL(lv_xy, &ego_sl)) {
      ego_heading = ego_ref_line->reference_line().GetReferencePoint(ego_sl.s()).theta();
    }
    constexpr double kMaxHeadingDiff = 40.0 * M_PI / 180.0;
    double heading_diff = std::fabs(pnc::NormalizeAngle(target_heading - ego_heading));
    if (heading_diff > kMaxHeadingDiff) return false;
  }

  // Pre-compute ego SL boundary on ego reference line once, reused both in find_leading_on_lane and step 2 to avoid
  // redundant GetSLBoundary(ego_box).
  SLBoundary cached_ego_boundary;
  bool cached_ego_boundary_valid = ego_ref_line->reference_line().GetSLBoundaryFast(ego_box, &cached_ego_boundary);

  // 次近候选：lambda 捕获、随 final 决策统一输出，仅调试用。
  std::string ego_lane_second_id;
  LonState ego_lane_second_state(1e6, 0.0, 0.0);

  // Helper: find closest vehicle ahead on a given lane (uses cached_ego_boundary).
  auto find_leading_on_lane = [&](const std::string& lane_id, std::pair<std::string, LonState>* result) -> bool {
    // Project ego onto this lane's reference line
    auto lane_ref_line = frame->FindReferenceLineInfoById(lane_id);
    if (lane_ref_line == nullptr) return false;
    if (!cached_ego_boundary_valid) return false;
    const auto& ego_sl_boundary = cached_ego_boundary;

    const double lane_half_width = lane_ref_line->reference_line().lane_width() * 0.5;
    // Minimum lateral speed (m/s) to consider an obstacle as cutting in, instead of a fixed heading-angle threshold
    // (a slow vehicle with a large yaw would otherwise be wrongly classified as cutting in).
    constexpr double kMinLateralSpeed = 0.0;
    constexpr double kEpsL = -0.05;

    // 半径 ≤500m 时盒体几何误差大，供 not_in_front 旁路判断（与 No_inlane 口径一致）。
    const double ego_step_kappa = initial_point.path_point().kappa();
    const double ego_step_turn_radius = std::abs(ego_step_kappa) > pnc::kMathEpsilon
        ? 1.0 / std::abs(ego_step_kappa) : std::numeric_limits<double>::max();
    const bool ego_on_sharp_curve = ego_step_turn_radius <= 500.0;

    bool found = false;
    double min_longi_dist = std::numeric_limits<double>::max();
    std::string min_obst_id;
    LonState min_lon_state;
    // 次近候选（仅调试）。LonState 默认构造未初始化，仅在 second_obst_id 非空时读取。
    double second_longi_dist = std::numeric_limits<double>::max();
    std::string second_obst_id;
    LonState second_lon_state;

    // Scan all obstacles across every lane group.
    for (const auto& kv : obstacle_groups_) {
      for (const auto& obs : kv.second) {
        if (obs.is_ego) continue;
        double in_front_tol = 0.3;
        if (obs.pt.v() < 0.1) {
          in_front_tol = 0.05;
        } else if (obs.sub_type == pnc::PerceptionObstacle::ST_TRAFFIC_CONE || 
                   obs.sub_type == pnc::PerceptionObstacle::ST_OTHER_CONE) {
          in_front_tol = -0.25;
        } else if (obs.sub_type == pnc::PerceptionObstacle::ST_PEDESTRIAN) {
          // 行人：放宽“在前方”判定
          in_front_tol = 0.4;
        }
        if (!IsObstacleInFront(ego_box, obs.bounding_box, in_front_tol)) {
          // 弯道上组合盒“在前方”判定会误杀顺弧前车，跳过该过滤，前后关系交由 SL 纵向判定；
          // sharp_turn_active_ 锁存覆盖进出弯窗口。未做 gap 贴边且无 gap 前车时同样旁路。
          if (ego_on_sharp_curve || sharp_turn_active_ ||
              (std::fabs(lat_track_offset_) < 1e-6 && !gap_front_id.empty())) {
            if (FLAGS_enable_eudm_debug_print) {
              AINFO << "[EUDM/ForwardSim] FindLeadingOnLane bypass lane=" << lane_id << " obs=" << obs.obst_id
                    << " group=" << kv.first << " why=not_in_front_on_curve radius=" << ego_step_turn_radius
                    << " sharp_turn_active=" << sharp_turn_active_;
            }
            // 旁路会放行并排长车等实际不在前方的目标，故按领航走廊复核：自车贴近领航轨迹（|l|<0.25）时，
            // 候选在领航轨迹上的最近横向投影超出走廊（牵引半宽-0.1）=> 不在跟随通道内，维持排除。领航车豁免。
            if (!obs.is_lead_vehicle) {
              auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
              if (platoon_ref_line != nullptr) {
                pnc::SLPoint ego_platoon_sl;
                if (action.lat_action() == EudmLatAction::PLATOON_FOLLOWING &&
                    platoon_ref_line->reference_line().XYToSL(ego_xy, &ego_platoon_sl)) {
                  const double ego_lat_abs = std::fabs(ego_platoon_sl.l());
                  // 走廊阈值：|l|<0.3 用固定走廊（牵引半宽+0.1）；否则且无 gap 前车时放宽到牵引半宽+|l|。
                  const double tractor_half_width =
                      pnc::TruckConfigProvider::GetConfig().tractor_config().width() / 2.0;
                  bool apply_corridor_check = (ego_lat_abs < 0.3);
                  double leader_corridor_half = tractor_half_width + 0.1;
                  if (!apply_corridor_check && gap_front_id.empty()) {
                    apply_corridor_check = true;
                    leader_corridor_half = tractor_half_width + ego_lat_abs;
                  }
                  if (apply_corridor_check) {
                    SLBoundary obs_sl_on_leader;
                    if (platoon_ref_line->reference_line().GetSLBoundaryFast(obs.bounding_box, &obs_sl_on_leader)) {
                      const double lat_lo = obs_sl_on_leader.start_l();
                      const double lat_hi = obs_sl_on_leader.end_l();
                      const double obs_lat = (lat_lo <= 0.0 && lat_hi >= 0.0)
                                                 ? 0.0
                                                 : std::fmin(std::fabs(lat_lo), std::fabs(lat_hi));
                      if (obs_lat > leader_corridor_half) {
                        if (FLAGS_enable_eudm_debug_print) {
                          AINFO << "[EUDM/ForwardSim] FindLeadingOnLane skip lane=" << lane_id
                                << " obs=" << obs.obst_id << " group=" << kv.first
                                << " why=bypass_off_leader_corridor ego_l_on_leader=" << ego_platoon_sl.l()
                                << " obs_lat=" << obs_lat << " thr=" << leader_corridor_half;
                        }
                        continue;
                      }
                    }
                  }
                }
                
              }
            }
          } else {
            if (FLAGS_enable_eudm_debug_print) {
              AINFO << "[EUDM/ForwardSim] FindLeadingOnLane skip lane=" << lane_id << " obs=" << obs.obst_id
                    << " group=" << kv.first << " why=not_in_front v=" << obs.pt.v() << " tol=" << in_front_tol
                    << " radius=" << ego_step_turn_radius << " sharp_turn_active=" << sharp_turn_active_;
            }
            continue;
          }
        }
        // Project the obstacle's bounding box onto this lane's reference line.
        // Same-lane obstacles already have sl_boundary on this line; cross-lane obstacles need GetSLBoundary.
        SLBoundary obs_sl_on_lane;
        if (kv.first == lane_ref_line->reference_line().id()) {
          obs_sl_on_lane = obs.sl_boundary;
        } else if (!lane_ref_line->reference_line().GetSLBoundaryFast(obs.bounding_box, &obs_sl_on_lane)) {
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] FindLeadingOnLane skip lane=" << lane_id << " obs=" << obs.obst_id
                  << " group=" << kv.first << " why=sl_project_fail";
          }
          continue;
        }
        double obs_theta = 0.0, obs_v = 0.0;
        LeadMotionAtStartS(obs, LowerLeadStartSByTrailer(lane_ref_line->reference_line(), obs, &obs_sl_on_lane),
                           &obs_theta, &obs_v);

        const double obs_l_min = obs_sl_on_lane.start_l();
        const double obs_l_max = obs_sl_on_lane.end_l();
        bool No_inlane = obs_l_min >= lane_half_width - kEpsL || obs_l_max <= -lane_half_width + kEpsL;
        // Only consider obstacles ahead of the ego.
        double longi_dist = obs_sl_on_lane.start_s() - ego_sl_boundary.end_s();

        // 后方容差随目标车长缩放：obs 前缘至多落后自车前缘 obs.length。
        if (longi_dist <= -obs.length) {
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] FindLeadingOnLane skip lane=" << lane_id << " obs=" << obs.obst_id
                  << " group=" << kv.first << " why=behind_front_edge longi=" << longi_dist
                  << " obs_len=" << obs.length;
          }
          continue;
        }
        // Obstacle must have its rear edge ahead of ego's rear edge, so vehicles that are fully behind the ego are
        // excluded.
        if (obs_sl_on_lane.end_s() < ego_sl_boundary.end_s()) {
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] FindLeadingOnLane skip lane=" << lane_id << " obs=" << obs.obst_id
                  << " group=" << kv.first << " why=fully_behind_ego obs_s=[" << obs_sl_on_lane.start_s() << ","
                  << obs_sl_on_lane.end_s() << "] ego_end_s=" << ego_sl_boundary.end_s();
          }
          continue;
        }
        if ((obs_sl_on_lane.start_l() >= ego_sl_boundary.end_l() + in_front_tol ||
            obs_sl_on_lane.end_l() <= ego_sl_boundary.start_l() - in_front_tol)) {
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] FindLeadingOnLane skip lane=" << lane_id << " obs=" << obs.obst_id
                  << " group=" << kv.first << " why=lateral_out_of_ego_range obs_l=[" << obs_sl_on_lane.start_l()
                  << "," << obs_sl_on_lane.end_l() << "] ego_l=[" << ego_sl_boundary.start_l() << ","
                  << ego_sl_boundary.end_l() << "] lat_tol=" << in_front_tol << " longi=" << longi_dist;
          }
          continue;
        }
        // 锥桶：自车沿领航轨迹（|l|<0.2）时，锥桶到该线最近横向投影 > 自车半宽-0.1（不在车身包络内）则跳过；
        // 仍压在走廊内的保留为候选（占道施工）。
        if (obs.sub_type == pnc::PerceptionObstacle::ST_TRAFFIC_CONE || 
            obs.sub_type == pnc::PerceptionObstacle::ST_OTHER_CONE) {
          auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
          if (platoon_ref_line != nullptr) {
            pnc::SLPoint ego_platoon_sl;
            if (platoon_ref_line->reference_line().XYToSL(ego_xy, &ego_platoon_sl) && 
                std::fabs(ego_platoon_sl.l()) < 0.25) {
              SLBoundary cone_sl_on_leader;
              if (platoon_ref_line->reference_line().GetSLBoundaryFast(obs.bounding_box, &cone_sl_on_leader)) {
                const double lat_lo = cone_sl_on_leader.start_l();
                const double lat_hi = cone_sl_on_leader.end_l();
                const double cone_lat = (lat_lo <= 0.0 && lat_hi >= 0.0)
                                            ? 0.0
                                            : std::fmin(std::fabs(lat_lo), std::fabs(lat_hi));
                const double leader_corridor_half =
                    pnc::TruckConfigProvider::GetConfig().tractor_config().width() / 2.0 - 0.1;
                if (cone_lat > leader_corridor_half) {
                  if (FLAGS_enable_eudm_debug_print) {
                    AINFO << "[EUDM/ForwardSim] FindLeadingOnLane skip lane=" << lane_id << " obs=" << obs.obst_id
                          << " group=" << kv.first << " why=cone_off_leader_corridor ego_l_on_leader="
                          << ego_platoon_sl.l() << " cone_lat=" << cone_lat << " thr=" << leader_corridor_half;
                  }
                  continue;
                }
              }
            }
          }
        }
        
        // 静止目标可绕行则不作前车候选：交给 CanMergeAwayStaticLeading 沿 path_ptr 扫掠（任一位姿净距
        // 均 >= margin 即可绕行）。门禁按廉价优先：编队 → 慢速(v<0.2) → 无 gap 贴边 → 不在前方 → 扫掠；
        // 领航车/行人/动态目标在函数内部已豁免。
        const bool mg_platoon = action.lat_action() == EudmLatAction::PLATOON_FOLLOWING;
        const bool mg_slow = obs.is_static || obs_v < 0.2;
        const bool mg_no_lat_offset = std::fabs(lat_track_offset_) < 1e-6;
        const bool mg_not_in_front = !IsObstacleInFront(ego_box, obs.bounding_box, 0.0);
        const bool mg_path_ok = path_ptr != nullptr && path_ptr->size() >= 2;
        if (mg_platoon && mg_slow && mg_no_lat_offset && mg_not_in_front && mg_path_ok &&
            CanMergeAwayStaticLeading(initial_point, &obs, path_ptr)) {
          // 置位后本 future 限加速（>=1m/s 时 max_acc=0，<1m/s 仍可起步）；每 future 开头清 false。
          merge_away_excluded_ = true;
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] FindLeadingOnLane skip lane=" << lane_id
                  << " obs=" << obs.obst_id << " group=" << kv.first
                  << " why=can_merge_away_static v=" << obs_v;
          }
          continue;
        }

        // 已确立 gap 前车（自车正并入目标道）时跳过跨组"切入趋势"过滤，目标道前车直接进候选。
        const bool ego_cut_in_scenario = !gap_front_id.empty();
        const bool on_lead_target_lane = !lead_vehicle_target_lane_id_.empty() &&
                                         lead_vehicle_target_lane_id_ == lane_id;
        if (kv.first != lane_id && !ego_cut_in_scenario && on_lead_target_lane) {
          // Cross-lane obstacle: count it as a leading vehicle only if it tends to cut
          // in.  Besides intruding into the lane (edge inside lane half width):
          // 1. same general direction as the lane/ego (|heading diff| < 90 deg),
          //    excluding oncoming / cross traffic; and
          // 2. its heading lateral component points toward the lane centerline.
          if (No_inlane) {
            // 自车在车道内且半径 >50m 时滤过该目标（≤50m 弯道投影误差大，不滤）。
            const double kappa = plannig_start_point_.path_point().kappa();
            const double turn_radius = std::abs(kappa) > pnc::kMathEpsilon ? 1.0 / std::abs(kappa) : std::numeric_limits<double>::max();
            if (turn_radius > 80.0 && ego_sl_boundary.start_l() > -lane_half_width && ego_sl_boundary.end_l() < lane_half_width) {
              if (FLAGS_enable_eudm_debug_print) {
                AINFO << "[EUDM/ForwardSim] FindLeadingOnLane skip lane=" << lane_id << " obs=" << obs.obst_id
                      << " group=" << kv.first << " why=no_inlane_straight obs_l=[" << obs_l_min << "," << obs_l_max
                      << "] half_w=" << lane_half_width << " ego_l=[" << ego_sl_boundary.start_l() << ","
                      << ego_sl_boundary.end_l() << "] turn_radius=" << turn_radius;
              }
              continue;
            }
          }

          // Obstacle's lateral center relative to the lane centerline.
          const double obs_l_center = (obs_l_min + obs_l_max) / 2.0;
          // Lane heading at the obstacle's projection, as the reference direction of the lane the obstacle may cut into.
          const double lane_heading = lane_ref_line->reference_line().GetReferencePoint(obs_sl_on_lane.start_s()).theta();
          // Signed angle of the obstacle's heading relative to the lane direction: > 0 -> heading toward +l (left), < 0 ->
          // toward -l.
          const double signed_angle = pnc::NormalizeAngle(obs_theta - lane_heading);

          // Exclude oncoming / cross traffic (heading opposite to lane).
          if (std::fabs(signed_angle) >= M_PI / 2.0) {
            if (FLAGS_enable_eudm_debug_print) {
              AINFO << "[EUDM/ForwardSim] FindLeadingOnLane skip lane=" << lane_id << " obs=" << obs.obst_id
                    << " group=" << kv.first << " why=oncoming signed_angle=" << signed_angle;
            }
            continue;
          }
          // Lateral velocity of the obstacle relative to the lane direction.
          const double lat_vel = obs_v * std::sin(signed_angle);
          // Cutting-in tendency: the lateral velocity must be large enough (so slow / parallel-but-straddling vehicles are
          // not counted) and must point from the obstacle's side toward the lane centerline, i.e. obs_l_center and
          // signed_angle have opposite signs.
          const bool obs_one_side = obs_l_min * obs_l_max > 0.0;
          const double obs_edge_to_line = std::fmin(std::fabs(obs_l_min), std::fabs(obs_l_max));
          if (obs_one_side && obs_edge_to_line > lane_half_width - 0.25 * obs.width &&
              (std::fabs(lat_vel) <= kMinLateralSpeed || (obs_l_center * signed_angle) >= 0.0)) {
            if (FLAGS_enable_eudm_debug_print) {
              AINFO << "[EUDM/ForwardSim] FindLeadingOnLane skip lane=" << lane_id << " obs=" << obs.obst_id
                    << " group=" << kv.first << " why=no_cutin_tendency lat_vel=" << lat_vel
                    << " obs_l_center=" << obs_l_center << " signed_angle=" << signed_angle;
            }
            continue;
          }
        }

        // 最近/次近两档筛选：新候选先算投影速度，再同步更新两档；
        if (longi_dist < min_longi_dist || longi_dist < second_longi_dist) {
          // 若障碍物航向与自车航向差 > 70°，将其速度投影到车道参考线切线方向 （与 FindLeadVehicleOnLeaderRefLine 保持一致，加速度不投影）。
          double leading_v = obs_v;
          const double heading_diff = std::fabs(pnc::NormalizeAngle(obs_theta - initial_point.path_point().theta()));
          if (heading_diff > 70.0 * M_PI / 180.0) {
            const double lane_heading = lane_ref_line->reference_line() .GetReferencePoint(obs_sl_on_lane.start_s()).theta();
            const double proj = std::cos(pnc::NormalizeAngle(obs_theta - lane_heading));
            leading_v *= proj;
          }
          const LonState cand_state(longi_dist, leading_v, obs.pt.a());
          if (longi_dist < min_longi_dist) {
            if (found) {
              second_longi_dist = min_longi_dist;
              second_obst_id = min_obst_id;
              second_lon_state = min_lon_state;
            }
            min_longi_dist = longi_dist;
            min_obst_id = obs.obst_id;
            min_lon_state = cand_state;
            found = true;
          } else {
            second_longi_dist = longi_dist;
            second_obst_id = obs.obst_id;
            second_lon_state = cand_state;
          }
        }
      }
    }

    if (found) {
      result->first = min_obst_id;
      result->second = min_lon_state;
      ego_lane_second_id = second_obst_id;
      ego_lane_second_state = second_obst_id.empty() ? LonState(1e6, 0.0, 0.0) : second_lon_state;
      return true;
    }
    return false;
  };
  // 1. Find leading vehicle on ego lane (nearest ref line excluding platoon ref)
  std::pair<std::string, LonState> ego_lane_leading;
  bool found_ego_lane = find_leading_on_lane(ego_lane_id, &ego_lane_leading);

  // No usable platoon leader, or a LANE_KEEPING sequence: only the ego lane's own leading vehicle matters. For lane
  // keeping the platoon leader may sit in another lane and be longitudinally nearer, which must not turn it into the
  // ego's leading vehicle.
  if (!LeadVehicle::Instance()->is_valided() && action.lat_action() == EudmLatAction::LANE_KEEPING) {
    if (found_ego_lane) {
      *leading_vehicle = ego_lane_leading;
      if (second_leading_vehicle != nullptr) {
        second_leading_vehicle->first = ego_lane_second_id;
        second_leading_vehicle->second = ego_lane_second_state;
      }
      return true;
    }
    return false;
  }

  // If PLATOON_FOLLOWING + CONSERVATIVE + leader is lane-changing,ignore the vehicle directly ahead in the ego lane.
  // if (found_ego_lane && action.lat_action() == EudmLatAction::PLATOON_FOLLOWING && 
  //     action.lon_action() == EudmLonAction::CONSERVATIVE &&
  //     LeadVehicle::Instance()->is_valided() && LeadVehicle::Instance()->is_lane_change()) {
  //   found_ego_lane = false;
  // }
  //If ego lane leading vehicle is the lead vehicle, return immediately
  if (found_ego_lane && LeadVehicle::Instance()->is_valided() && LeadVehicle::Instance()->obstacle_ptr() != nullptr &&
      ego_lane_leading.first == LeadVehicle::Instance()->obstacle_ptr()->id() &&
      !LeadVehicle::Instance()->is_lane_change()) {
    *leading_vehicle = ego_lane_leading;
    if (second_leading_vehicle != nullptr) {
      second_leading_vehicle->first = ego_lane_second_id;
      second_leading_vehicle->second = ego_lane_second_state;
    }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] FindEgosLeadingVehicle: final leading_id=" << leading_vehicle->first
            << " state(s,v,a)=" << leading_vehicle->second(0) << "," << leading_vehicle->second(1)
            << "," << leading_vehicle->second(2) << " path=ego_lane_is_lead";
      if (!ego_lane_second_id.empty()) {
        AINFO << "[EUDM/ForwardSim] FindEgosLeadingVehicle: second_nearest=" << ego_lane_second_id
              << " state(s,v,a)=" << ego_lane_second_state(0) << "," << ego_lane_second_state(1)
              << "," << ego_lane_second_state(2) << " path=ego_lane_is_lead";
      }
    }
    return true;
  }

  // 2.
  // If ego is on a different lane from the leader, compare ego_lane_leading with the leader's longitudinal distance
  // and pick the smaller one.
  if (LeadVehicle::Instance()->is_valided() && LeadVehicle::Instance()->obstacle_ptr() != nullptr) {
    // Find lead vehicle's latest simulated position and bounding box from obstacle_groups_
    pnc::Vec2d lead_pos;
    pnc::Box2d lead_bounding_box;
    const ObstacleInfo* lead_info = nullptr;
    double lead_v = 0.0;
    double lead_a = 0.0;
    bool found_lead_sim = false;
    std::string lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
    for (const auto& kv : obstacle_groups_) {
      for (const auto& obs : kv.second) {
        if (obs.is_lead_vehicle && !obs.is_ego && obs.obst_id == lead_id) {
          lead_pos = pnc::Vec2d(obs.pt.path_point().x(), obs.pt.path_point().y());
          lead_bounding_box = obs.bounding_box;
          lead_info = &obs;
          lead_v = obs.pt.v();
          lead_a = obs.pt.a();
          found_lead_sim = true;
          break;
        }
      }
      if (found_lead_sim) break;
    }
    if (!found_lead_sim) return false;

    // ego_box projection already done in find_leading_on_lane (same ref line since always called with ego_lane_id).
    // Use the cached result.
    SLBoundary lead_sl_boundary;
    double leader_longi_dist = std::numeric_limits<double>::max();
    if (!ego_ref_line->reference_line().GetSLBoundaryFast(lead_bounding_box, &lead_sl_boundary)) return false;
    double lead_theta = 0.0;
    LeadMotionAtStartS(*lead_info, LowerLeadStartSByTrailer(ego_ref_line->reference_line(), *lead_info,
                                                            &lead_sl_boundary),
                       &lead_theta, &lead_v);

    if (!cached_ego_boundary_valid) return false;
    leader_longi_dist = lead_sl_boundary.start_s() - cached_ego_boundary.end_s();
    leader_longi_dist = std::max(0.0, leader_longi_dist);
    if (found_ego_lane && lead_vehicle_target_lane_id_ != ego_lane_id) {
      if (ego_lane_leading.second(0) < leader_longi_dist) {
        *leading_vehicle = ego_lane_leading;
      } else {
        leading_vehicle->first = LeadVehicle::Instance()->obstacle_ptr()->id();
        leading_vehicle->second = LonState(leader_longi_dist, lead_v, lead_a);
      }
    } else if (found_ego_lane) {
      *leading_vehicle = ego_lane_leading;
    } else {
      leading_vehicle->first = LeadVehicle::Instance()->obstacle_ptr()->id();
      leading_vehicle->second = LonState(leader_longi_dist, lead_v, lead_a);
    }
    // 整体次近：主目标为自车道最近时取“领航车 vs 自车道次近”更近者；主目标为领航车时取自车道最近。
    // 仅经 second_leading_vehicle 输出（不参与决策）。
    std::string second_id;
    LonState second_state(1e6, 0.0, 0.0);
    if (found_ego_lane && leading_vehicle->first == ego_lane_leading.first) {
      second_id = ego_lane_second_id;
      second_state = ego_lane_second_state;
      if (lead_id != leading_vehicle->first && leader_longi_dist < second_state(0)) {
        second_id = lead_id;
        second_state = LonState(leader_longi_dist, lead_v, lead_a);
      }
    } else if (found_ego_lane && ego_lane_leading.first != leading_vehicle->first) {
      second_id = ego_lane_leading.first;
      second_state = ego_lane_leading.second;
    } else if (!ego_lane_second_id.empty() && ego_lane_second_id != leading_vehicle->first) {
      second_id = ego_lane_second_id;
      second_state = ego_lane_second_state;
    }
    if (second_leading_vehicle != nullptr) {
      second_leading_vehicle->first = second_id;
      second_leading_vehicle->second = second_state;
    }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] FindEgosLeadingVehicle: final leading_id=" << leading_vehicle->first
            << " state(s,v,a)=" << leading_vehicle->second(0) << "," << leading_vehicle->second(1)
            << "," << leading_vehicle->second(2) << " path=compare";
      if (!second_id.empty()) {
        AINFO << "[EUDM/ForwardSim] FindEgosLeadingVehicle: second_nearest=" << second_id
              << " state(s,v,a)=" << second_state(0) << "," << second_state(1) << "," << second_state(2)
              << " path=compare";
      }
    }
    return true;
  } else return false;
}

bool ForwardSimulation::FindLeadVehicleOnLeaderRefLine(Frame* const frame,
                                                       const CandidateTrajectoryPoint& initial_point,
                                                       std::pair<std::string, LonState>* const leading_vehicle,
                                                       const std::string& lc_avoid_target_id, bool platoon_only,
                                                       std::pair<std::string, LonState>* const second_leading_vehicle,
                                                       const std::vector<pnc::PathPoint>* path_ptr) {
  // 出参先置空（无次近）：后续 found 分支按需填充；提前 return 的分支保持为空。
  if (second_leading_vehicle != nullptr) {
    second_leading_vehicle->first.clear();
    second_leading_vehicle->second = LonState(1e6, 0.0, 0.0);
  }
  merge_away_excluded_ = false;
  auto leader_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
  if (leader_ref_line == nullptr) return false;

  // Project ego onto the leader's reference line
  pnc::Vec2d ego_xy(initial_point.path_point().x(), initial_point.path_point().y());
  SLBoundary ego_sl_boundary;
  pnc::Box2d ego_box = pnc::TruckStateProvider::is_trailer_jointed()
                     ? pnc::TruckHelper::TractorTrailerBox(initial_point.path_point())
                     : pnc::TruckHelper::TractorBox(initial_point.path_point());
  if (!leader_ref_line->reference_line().GetSLBoundaryFast(ego_box, &ego_sl_boundary)) return false;

  // Find the closest vehicle ahead across all obstacle groups, projecting each obstacle's bounding box onto the
  // leader's reference line.
  double kLatRange = 0.2;

  double min_longi_dist = std::numeric_limits<double>::max();
  bool found = false;
  // 距离第二近的前车候选（仅调试输出用），只在 second_obst_id 非空时读取。
  double second_longi_dist = std::numeric_limits<double>::max();
  std::string second_obst_id;
  LonState second_lon_state;

  // 后轴中心（initial_point）在领航参考线上的横向投影：用 [l-半宽, l+半宽] 走廊做二次横向判定，
  // 大曲率段牵引车+挂车长盒投影畸变产生的假重叠在此被过滤。
  pnc::SLPoint ego_rear_axle_sl;
  const bool rear_axle_sl_valid = leader_ref_line->reference_line().XYToSL(ego_xy, &ego_rear_axle_sl);
  const double ego_half_width = ego_box.width() * 0.5;
  const double ego_l_left = rear_axle_sl_valid ? ego_rear_axle_sl.l() + ego_half_width : 0.0;   // 左边界投影值
  const double ego_l_right = rear_axle_sl_valid ? ego_rear_axle_sl.l() - ego_half_width : 0.0;  // 右边界投影值

  for (const auto& kv : obstacle_groups_) {
    for (const auto& obs : kv.second) {
      if (obs.is_ego) continue;
      // Project obstacle's bounding box onto leader's reference line.
      // Same-lane obstacles already have sl_boundary on this line; cross-lane obstacles need GetSLBoundary.
      SLBoundary obs_sl_on_leader;
      if (kv.first == leader_ref_line->reference_line().id()) {
        obs_sl_on_leader = obs.sl_boundary;
      } else if (!leader_ref_line->reference_line().GetSLBoundaryFast(obs.bounding_box, &obs_sl_on_leader)) continue;
      double obs_theta = 0.0, obs_v = 0.0;
      LeadMotionAtStartS(obs, LowerLeadStartSByTrailer(leader_ref_line->reference_line(), obs, &obs_sl_on_leader),
                         &obs_theta, &obs_v);
      double longi_dist = obs_sl_on_leader.start_s() - ego_sl_boundary.end_s();
      double longi_dist_end = obs_sl_on_leader.end_s() - ego_sl_boundary.end_s();
      if (!obs.is_lead_vehicle && longi_dist_end <= 0.3) continue;
      // Check lateral overlap
      const double overlap = std::min(obs_sl_on_leader.end_l(), ego_sl_boundary.end_l()) -
                             std::max(obs_sl_on_leader.start_l(), ego_sl_boundary.start_l());
      const bool is_cone = (obs.sub_type == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
                            obs.sub_type == pnc::PerceptionObstacle::ST_OTHER_CONE);
      // 普通障碍允许 0.2m 未重叠；锥桶需压入自车走廊 >=0.4m 才算前车候选
      const double min_overlap = is_cone ? 0.4 : -kLatRange;
      // 领航车不做横向 overlap 判定：领航变道时其在领航参考线上居中，自车边界投影还在旧车道一侧，必然超限而被漏选。
      if (!obs.is_lead_vehicle && overlap < min_overlap) {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] FindLeadVehicleOnLeaderRefLine skip obs=" << obs.obst_id
                << " why=leader_line_lat overlap=" << overlap << " min_overlap=" << min_overlap
                << " ego_l=[" << ego_sl_boundary.start_l() << "," << ego_sl_boundary.end_l() << "] obs_l=["
                << obs_sl_on_leader.start_l() << "," << obs_sl_on_leader.end_l() << "]";
        }
        continue;
      }
      // 后轴中心±半宽走廊二次过滤：与上面同口径（带符号 overlap、锥桶需侵入 >=0.4m）、领航车同样豁免；投影失败时跳过该过滤保持原行为。
      if (rear_axle_sl_valid && !obs.is_lead_vehicle) {
        const double overlap_rear = std::min(obs_sl_on_leader.end_l(), ego_l_left) -
                                    std::max(obs_sl_on_leader.start_l(), ego_l_right);
        if (overlap_rear < min_overlap) {
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] FindLeadVehicleOnLeaderRefLine skip obs=" << obs.obst_id
                  << " why=rear_axle_lat overlap=" << overlap_rear << " min_overlap=" << min_overlap
                  << " ego_l=[" << ego_l_right << "," << ego_l_left << "] obs_l=["
                  << obs_sl_on_leader.start_l() << "," << obs_sl_on_leader.end_l() << "]";
          }
          continue;
        }
      }
      // 静止/近静止目标是否可略过：与 FindLeadingOnLane 用同一判据（沿自车实际路径 path_ptr 做扫掠，
      // 路径上任一自车位姿与目标 box 的净距都 >= margin 即判定可绕行），通过则不作为前车候选。
      // 本函数此前没有该类过滤，是"投影落在领航参考线上、实际却在侧方车道"的静止目标进 CACC 的通道。
      // 判断顺序（廉价优先）：非领航 → 静止或 v<0.2 → lat_track_offset==0（本步未做 gap 横向贴边）
      // → 盒体判定"不在自车前方" → 沿路径扫掠。领航车在此显式豁免（函数内其余横向门同样豁免）。
      if (!obs.is_lead_vehicle && (obs.is_static || obs.pt.v() < 0.2) &&
          std::fabs(lat_track_offset_) < 1e-6 &&
          !IsObstacleInFront(ego_box, obs.bounding_box, 0.0) && path_ptr != nullptr && path_ptr->size() >= 2 &&
          CanMergeAwayStaticLeading(initial_point, &obs, path_ptr)) {
          merge_away_excluded_ = true;
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] FindLeadVehicleOnLeaderRefLine skip obs=" << obs.obst_id
                << " why=can_merge_away_static v=" << obs.pt.v() << " longi=" << longi_dist << " obs_l=["
                << obs_sl_on_leader.start_l() << "," << obs_sl_on_leader.end_l() << "]";
        }
        continue;
      }
      // Skip if this obstacle is the side obstacle (target_obs) found by FindNearestLcSideObstacle and it is not
      // actually in front of the ego (beside or behind).
      // Uses IsObstacleInFront with tolerance 0.3m to account for small longitudinal overlap.
      if (platoon_only && !lc_avoid_target_id.empty() && obs.obst_id == lc_avoid_target_id) {
        if (!IsObstacleInFront(ego_box, obs.bounding_box, 0.3)) continue;
      }
      // 最近/次近两档距离筛选：次近仅用于调试输出，观察被选前车之外的次近候选。
      if (longi_dist < min_longi_dist || longi_dist < second_longi_dist) {
        double leading_v = obs_v;
        const double heading_diff = std::fabs(pnc::NormalizeAngle(obs_theta - initial_point.path_point().theta()));
        if (heading_diff > 70.0 * M_PI / 180.0) {
          const double lane_heading = leader_ref_line->reference_line() .GetReferencePoint(obs_sl_on_leader.start_s()).theta();
          leading_v = obs_v * std::cos(pnc::NormalizeAngle(obs_theta - lane_heading));
        }
        const LonState cand_state(longi_dist, leading_v, obs.pt.a());
        if (longi_dist < min_longi_dist) {
          if (found) {
            second_longi_dist = min_longi_dist;
            second_obst_id = leading_vehicle->first;
            second_lon_state = leading_vehicle->second;
          }
          min_longi_dist = longi_dist;
          leading_vehicle->first = obs.obst_id;
          leading_vehicle->second = cand_state;
          found = true;
        } else {
          second_longi_dist = longi_dist;
          second_obst_id = obs.obst_id;
          second_lon_state = cand_state;
        }
      }
    }
  }

  if (found) {
    if (second_leading_vehicle != nullptr && !second_obst_id.empty()) {
      second_leading_vehicle->first = second_obst_id;
      second_leading_vehicle->second = second_lon_state;
    }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] FindLeadVehicleOnLeaderRefLine: final leading_id=" << leading_vehicle->first << " state(s,v,a)="
            << leading_vehicle->second(0) << "," << leading_vehicle->second(1) << "," << leading_vehicle->second(2);
      if (!second_obst_id.empty()) {
        AINFO << "[EUDM/ForwardSim] FindLeadVehicleOnLeaderRefLine: second_nearest=" << second_obst_id
              << " state(s,v,a)=" << second_lon_state(0) << "," << second_lon_state(1) << "," << second_lon_state(2);
      }
    }
  } else if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] FindLeadVehicleOnLeaderRefLine: no lead found";
  }
  return found;
}

const ForwardSimulation::ObstacleInfo*
ForwardSimulation::FindNearestLcSideObstacle(const pnc::Box2d& ego_box, double side_sign, double* best_dist, bool consider_static) const {
  const double ego_heading = ego_box.heading();
  const double cos_h = std::cos(ego_heading);
  const double sin_h = std::sin(ego_heading);
  const pnc::Vec2d ego_center = ego_box.center();
  const double ego_half_width = ego_box.width() * 0.5;
  const double ego_half_length = ego_box.length() * 0.5;
  const double ego_v = plannig_start_point_.v();

  const ObstacleInfo* target_obs = nullptr;
  *best_dist = std::numeric_limits<double>::max();
  for (const auto& kv : obstacle_groups_) {
    for (const auto& obs : kv.second) {
      if (obs.is_ego || obs.is_lead_vehicle) continue;
      // Skip pedestrians, traffic cones, other cones, and static obstacles.
      if ((!consider_static && obs.is_static) || 
              obs.sub_type == pnc::PerceptionObstacle::ST_PEDESTRIAN ||
              obs.sub_type == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
              obs.sub_type == pnc::PerceptionObstacle::ST_OTHER_CONE) {
        continue;
      }
      // Skip obstacles with heading differing from ego by more than 45° (crossing traffic, stationary objects facing
      // sideways, etc.).
      {
        const double obs_heading = obs.pt.path_point().theta();
        const double heading_diff = std::fabs(pnc::NormalizeAngle(obs_heading - ego_heading));
        if (heading_diff > M_PI_4) continue;
      }
      const pnc::Vec2d rel(obs.init_box.center().x() - ego_center.x(), obs.init_box.center().y() - ego_center.y());
      const double lat = -rel.x() * sin_h + rel.y() * cos_h;
      // Only vehicles on the lane-change side and outside the ego body.
      if (lat * side_sign <= 0.0) continue;
      if (std::fabs(lat) <= ego_half_width + obs.init_box.width() * 0.5 - 0.25) continue;
      // obs 角点至少 3 个在自车航向投影的后方（沿自车航向投影位于自车 box 尾缘之后），视为 obs 整体落后于自车；
      // 且 obs 有角点相对自车航向投影的横向距离 < 自车半宽-0.2：属自车道正后方的跟车，尚未从侧方露头，
      // 不作为阻挡借道的侧向来车，直接跳过。
      {
        int behind_corner_count = 0;
        for (const auto& corner : obs.init_box.corners()) {
          const double dx = corner.x() - ego_center.x();
          const double dy = corner.y() - ego_center.y();
          if (dx * cos_h + dy * sin_h < -ego_half_length) ++behind_corner_count;  // 自车航向投影上位于自车box尾缘之后
        }
        // 除至多一个角点外全部在尾缘之后即视为整体落后（按角点数自适应）。
        if (behind_corner_count >= static_cast<int>(obs.init_box.corners().size()) - 1) {
          // obs 是否有角点落在自车半宽-0.2 的横向带内（相对自车航向投影）。
          constexpr double kEgoLaneFollowingMargin = 0.2;  // m
          bool any_corner_in_ego_lane = false;
          for (const auto& corner : obs.init_box.corners()) {
            const double dx = corner.x() - ego_center.x();
            const double dy = corner.y() - ego_center.y();
            if (std::fabs(-dx * sin_h + dy * cos_h) < ego_half_width - kEgoLaneFollowingMargin) {
              any_corner_in_ego_lane = true;
              break;
            }
          }
          if (any_corner_in_ego_lane) {
            if (FLAGS_enable_eudm_debug_print) {
              AINFO << "[EUDM/ForwardSim] FindNearestLcSideObstacle skip obs=" << obs.obst_id
                    << " why=following_behind_in_ego_lane";
            }
            continue;
          }
        }
      }
      // Longitudinal overlap check: the social vehicle's longitudinal projection must overlap with or be within a
      // dynamic range of the ego's longitudinal extent. The front range is fixed at 1m;
      // the rear range follows the same form as s_safe_init in ApplyGapBasedPlanning (s_min + headway * v + Tr_safe *
      // speed_error), so a social vehicle approaching from behind is still considered as a side obstacle from that safe
      // distance behind the ego. The range grows with the social vehicle's own speed and the closing speed.
      {
        constexpr double kFrontRange = 1.0;  // m
        // Same form as in ApplyGapBasedPlanning: s_min and Tr_safe are equal, the headway here is 0.2 (0.3 there), and
        // obst_v is the social vehicle's speed at the current simulation step instead of its speed at the scenario start.
        constexpr double kSRangeMin = 5.0;  // s_min
        constexpr double kTrHeadway = 0.2;  // Tr_headway
        constexpr double kTrSafe = 0.5;  // Tr_safe
        const double obst_v = obs.pt.v();
        const double init_speed_error = obst_v - ego_v;
        const double s_safe_base = kSRangeMin + kTrHeadway * obst_v + kTrSafe * init_speed_error;
        const double rear_range = (obst_v <= 0.1) ? std::max(s_safe_base, kSRangeMin / 2) : std::max(s_safe_base, kSRangeMin * 0.8);
        double min_lon = std::numeric_limits<double>::max();
        double max_lon = -std::numeric_limits<double>::max();
        for (const auto& corner : obs.init_box.corners()) {
          const pnc::Vec2d v = corner - ego_center;
          const double lon = v.x() * cos_h + v.y() * sin_h;
          min_lon = std::min(min_lon, lon);
          max_lon = std::max(max_lon, lon);
        }
        const double ego_rear = -ego_half_length - rear_range;
        const double ego_front = ego_half_length + kFrontRange;
        if (max_lon < ego_rear || min_lon > ego_front) continue;
      }
      const double dist = pnc::Box2d::ApproximateDistance(ego_box, obs.init_box);
      if (dist < *best_dist) {
        *best_dist = dist;
        target_obs = &obs;
      }
    }
  }
  return target_obs;
}

void ForwardSimulation::FindObstsLeadingVehicle(size_t index, const std::vector<ObstacleInfo>& obst_vec,
                                                const std::shared_ptr<ReferenceLineInfo>& current_ref_line,
                                                LonState* const leading_lon_state, std::string* const leading_id) {
  // 1. Default: use the next vehicle in the same lane (existing behavior).
  (*leading_lon_state)(0) = 1e6;
  (*leading_lon_state)(1) = 0.0;
  (*leading_lon_state)(2) = 0.0;
  if (leading_id != nullptr) leading_id->clear();

  if (current_ref_line == nullptr) return;

  const auto& current_obst = obst_vec[index];
  const std::string& current_lane_id = current_ref_line->reference_line().id();

  // Hoist invariants that depend only on current_obst / current_ref_line.
  const double lane_half_width = current_ref_line->reference_line().lane_width() * 0.5;
  constexpr double kEpsL = 0.1;
  const bool cur_fully_in_lane = current_obst.sl_boundary.start_l() > -lane_half_width + kEpsL &&
                                 current_obst.sl_boundary.end_l() < lane_half_width - kEpsL;
  const double cur_l_min = current_obst.sl_boundary.start_l();
  const double cur_l_max = current_obst.sl_boundary.end_l();
  const double cur_end_s = current_obst.sl_boundary.end_s();

  // Rough XY heading filter (for cross-lane obstacles before GetSLBoundary).
  const double ref_heading = current_ref_line->reference_line() .GetReferencePoint(current_obst.sl_boundary.start_s()).theta();
  const pnc::Vec2d heading_dir(std::cos(ref_heading), std::sin(ref_heading));
  const pnc::Vec2d cur_xy(current_obst.pt.path_point().x(), current_obst.pt.path_point().y());

  // 2. Scan ALL lanes in obstacle_groups_ for leading obstacles.
  for (const auto& kv : obstacle_groups_) {
    for (const auto& obs : kv.second) {
      if (obs.obst_id == current_obst.obst_id) continue;

      // Project the obstacle onto the current lane's reference line.
      // Same-lane obstacles already have sl_boundary on this line; cross-lane obstacles need GetSLBoundary.
      SLBoundary obs_sl_on_current;
      if (kv.first == current_lane_id) {
        obs_sl_on_current = obs.sl_boundary;
      } else {
        // Quick XY-based pre-filter before expensive GetSLBoundary.
        const pnc::Vec2d obs_xy(obs.pt.path_point().x(), obs.pt.path_point().y());
        const pnc::Vec2d rel = obs_xy - cur_xy;
        const double rough_longi = rel.x() * heading_dir.x() +
                                   rel.y() * heading_dir.y();
        if (rough_longi < -3.0) continue;
        if (!current_ref_line->reference_line().GetSLBoundaryFast(obs.bounding_box, &obs_sl_on_current)) continue;
      }

      if (obs_sl_on_current.end_s() < cur_end_s - 1.0) continue;
      // Check lateral overlap: the obstacle's edge must intrude into the current lane (i.e. its lateral extent overlaps
      // with the lane boundaries [-half_width, +half_width]).
      const double obs_l_min = obs_sl_on_current.start_l();
      const double obs_l_max = obs_sl_on_current.end_l();
      if (cur_fully_in_lane && (obs_l_min >= lane_half_width - kEpsL || obs_l_max <= -lane_half_width + kEpsL)) continue;
      // The cross-lane obstacle must also overlap the current obstacle laterally (same lateral corridor on the current
      // lane); otherwise it should not be treated as the current obstacle's leading vehicle.
      if (obs_l_min >= cur_l_max + 0.2 || obs_l_max <= cur_l_min - 0.2) {
        // 仅当本车是 FREIGHT_HAULER 时：横向虽不交叠，但 obs 在其航向正前方且沿航向距离 < 2.5m 仍保留为前车候选（卡车纵向错位场景）。
        const bool ahead_on_heading = current_obst.sub_type == pnc::PerceptionObstacle::ST_FREIGHT_HAULER &&
            IsObstacleInFront(current_obst.bounding_box, obs.bounding_box, -0.3) &&
            FrontDistanceAlongHeading(current_obst.bounding_box, obs.bounding_box) < 2.5;
        if (!ahead_on_heading) continue;
      }

      // If the candidate leading vehicle is the ego, only treat it as a leader if the obstacle is at least 2 m ahead of
      // the ego's rear edge in the ego's heading direction at the initial moment.
      if (obs.obst_id == "ego") {
        double lon_dist, lat_dist;
        pnc::Box2d::ComputeLonLatGap(obs.init_box, current_obst.init_box, &lon_dist, &lat_dist);
        if (IsObstacleAheadOfEgoRear(current_obst.init_box, obs.init_box, 2.0) &&
            lat_dist < 1.4 && !IsObstacleInFront(current_obst.init_box, obs.init_box, 0.05)) continue;
      }

      // Compare absolute start_s (consistent with the same-lane path). The caller will convert to relative gap later.
      const double obs_start_s = obs_sl_on_current.start_s();
      if (obs_start_s < (*leading_lon_state)(0)) {
        (*leading_lon_state)(0) = obs_start_s;
        (*leading_lon_state)(1) = obs.pt.v();
        (*leading_lon_state)(2) = obs.pt.a();
        if (leading_id != nullptr) *leading_id = obs.obst_id;
      }
    }
  }
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] FindObstsLeadingVehicle: cur=" << current_obst.obst_id
          << " final leading_id=" << (leading_id != nullptr ? *leading_id : std::string(""))
          << " state(s,v,a)=" << (*leading_lon_state)(0) << "," << (*leading_lon_state)(1)
          << "," << (*leading_lon_state)(2);
  }
}

bool ForwardSimulation::LowerLeadStartSByTrailer(const ReferenceLine& reference_line, const ObstacleInfo& obs,
                                                 SLBoundary* const sl_boundary) {
  if (!obs.is_lead_vehicle || !obs.has_trailer) return false;
  SLBoundary trailer_sl;
  if (!reference_line.GetSLBoundaryFast(obs.trailer_box, &trailer_sl, sl_boundary->start_s())) return false;
  // The trailer front sits at the hitch inside the leader box; anything else is a projection onto another branch
  constexpr double kAttachTol = 3.0;
  if (trailer_sl.end_s() < sl_boundary->start_s() - kAttachTol ||
      trailer_sl.end_s() > sl_boundary->end_s() + kAttachTol) {
    return false;
  }
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] LEAD_TRAILER_SL id=" << obs.obst_id << " rigid_start_s=" << sl_boundary->start_s()
          << " trailer_s=[" << trailer_sl.start_s() << "," << trailer_sl.end_s() << "]";
  }
  if (trailer_sl.start_s() >= sl_boundary->start_s()) return false;
  sl_boundary->set_start_s(trailer_sl.start_s());
  return true;
}

void ForwardSimulation::LeadMotionAtStartS(const ObstacleInfo& obs, bool from_trailer, double* const theta,
                                           double* const v) {
  *theta = obs.pt.path_point().theta();
  *v = obs.pt.v();
  if (!from_trailer) return;
  // The trailer rear moves along the trailer heading at v * cos(articulation)
  const double trailer_theta = obs.trailer_box.heading();
  *v *= std::cos(pnc::NormalizeAngle(*theta - trailer_theta));
  *theta = trailer_theta;
}

bool ForwardSimulation::PrecomputeLeadVehicle(Frame* const frame, EudmScenario* const scenario) {
  // Find the lead vehicle in obstacle_groups_ using the LeadVehicle singleton.
  const std::string lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
  if (lead_id.empty()) return false;

  ObstacleInfo* lead_obs = nullptr;
  std::string lead_lane_id;
  for (auto& kv : obstacle_groups_) {
    for (auto& obs : kv.second) {
      if (obs.is_lead_vehicle && !obs.is_ego && obs.obst_id == lead_id) {
        lead_obs = &obs;
        lead_lane_id = kv.first;
        break;
      }
    }
    if (lead_obs != nullptr) break;
  }
  if (lead_obs == nullptr || lead_lane_id.empty()) return false;

  auto lead_ref_line_info = frame->FindReferenceLineInfoById(lead_lane_id);
  if (lead_ref_line_info == nullptr) return false;
  const auto& target_path = lead_ref_line_info->reference_line().reference_points();

  const auto& lead_prediction = LeadVehicle::Instance()->prediction_trajectroy();
  if (lead_prediction.empty()) return false;

  const PurePursuitConfigs pp_params = config_.pp_params();
  const double target_speed = PlatoonInstruction::Instance()->command().target_speed();
  const double dt = config_.sim_time_step();
  constexpr int kNumPrecomputeSteps = 30;

  lead_precomputed_steps_.clear();
  lead_precomputed_steps_.reserve(kNumPrecomputeSteps);

  // Start from the lead vehicle's initial state.
  State current_state(lead_obs->pt.path_point().x(), lead_obs->pt.path_point().y(),
                      lead_obs->pt.path_point().theta(), lead_obs->pt.v());
  double current_s = lead_obs->pt.path_point().s();
  SLBoundary sl_boundary_pre(lead_obs->init_sl_boundary);
  CandidateTrajectoryPoint current_pt = lead_obs->pt;

  // Trailer: hitch fixed in the leader box frame, trailer heading follows the hitch (L4-46178)
  const bool has_trailer = lead_obs->has_trailer;
  double hitch_lon = 0.0, hitch_lat = 0.0, trailer_theta = 0.0;
  const double trailer_length = lead_obs->trailer_box.length();
  const double trailer_width = lead_obs->trailer_box.width();
  // Hitch to trailer axle, assuming about 3 m of rear overhang
  const double trailer_axle_dist = std::max(1.0, trailer_length - 3.0);
  pnc::Vec2d hitch;
  if (has_trailer) {
    trailer_theta = lead_obs->trailer_box.heading();
    hitch = lead_obs->trailer_box.center() + pnc::Vec2d::CreateUnitVec2d(trailer_theta) * (trailer_length / 2.0);
    const double lead_theta = current_state(2);
    const double dx = hitch.x() - current_state(0);
    const double dy = hitch.y() - current_state(1);
    hitch_lon = dx * std::cos(lead_theta) + dy * std::sin(lead_theta);
    hitch_lat = -dx * std::sin(lead_theta) + dy * std::cos(lead_theta);
  }

  for (int step = 0; step < kNumPrecomputeSteps; ++step) {
    // Build the follow path (same as in OtherAgentsForwardSimOneStep).
    std::vector<pnc::PathPoint> follow_path;
    follow_path.reserve(lead_prediction.size());
    for (const auto& prediction_point : lead_prediction) { 
      follow_path.push_back(prediction_point.path_point());
    }

    // Uniform acceleration bounded by target speed.
    // A (nearly) stationary lead vehicle must not be accelerated in the forward simulation, i.e. its acceleration is
    // clamped at 0 while deceleration is still allowed.
    const double lead_acceleration = LeadVehicle::Instance()->acceleration();
    double follow_acc = std::min(lead_acceleration, std::max(0.0, (target_speed - current_state(3)) / dt));
    if (lead_obs->init_v < 0.1) { follow_acc = std::min(follow_acc, 0.0); }

    // PurePursuit lateral control.
    State init_state = current_state;
    PurePursuitController pure_pursuit;
    pure_pursuit.Init(lead_obs->wheel_base, pp_params.lookahead_dist_ratio(), pp_params.min_lookahead_dist());
    double steer_angle = current_pt.delta();
    pure_pursuit.ComputeControlCommandWithShift(follow_path, init_state, 0.0, &steer_angle);

    // Vehicle model forward simulation.
    Control control(follow_acc, steer_angle);
    VehicleModel vehicle_model;
    vehicle_model.Init(lead_obs->wheel_base);
    State next_state = vehicle_model.UpdateState(init_state, control, dt);

    // Build the next CandidateTrajectoryPoint.
    CandidateTrajectoryPoint next_pt;
    auto* path_pt = next_pt.mutable_path_point();
    path_pt->set_x(next_state(0));
    path_pt->set_y(next_state(1));
    path_pt->set_theta(next_state(2));
    path_pt->set_kappa(std::tan(steer_angle) / lead_obs->wheel_base);
    next_pt.set_v(next_state(3));
    next_pt.set_is_lead(false);
    next_pt.set_a(follow_acc);
    next_pt.set_delta(steer_angle);
    next_pt.set_relative_time(current_pt.relative_time() + dt);
    current_s += std::hypot(next_state(0) - init_state(0), next_state(1) - init_state(1));
    path_pt->set_s(current_s);

    // Compute bounding_box and SL boundary.
    pnc::Box2d bounding_box(next_state(0), next_state(1), next_state(2), lead_obs->length, lead_obs->width);
    SLBoundary sl_boundary;
    if (!lead_ref_line_info->reference_line().GetSLBoundaryFast(bounding_box, &sl_boundary,
            (sl_boundary_pre.start_s() + sl_boundary_pre.end_s()) / 2.0)) {
      AWARN << "[EUDM/ForwardSim] PrecomputeLeadVehicle: GetSLBoundary " "failed at step " << step;
      break;
    }
    // Store the precomputed step (lightweight copy with only the fields needed for applying the cached data).
    lead_precomputed_steps_.emplace_back(sl_boundary, bounding_box, next_pt);
    if (has_trailer) {
      const double c = std::cos(next_state(2));
      const double sn = std::sin(next_state(2));
      const pnc::Vec2d next_hitch(next_state(0) + hitch_lon * c - hitch_lat * sn,
                                  next_state(1) + hitch_lon * sn + hitch_lat * c);
      const pnc::Vec2d move = next_hitch - hitch;
      if (move.Length() > 1e-3) {
        trailer_theta = pnc::NormalizeAngle(
            trailer_theta + move.Length() / trailer_axle_dist * std::sin(move.Angle() - trailer_theta));
      }
      hitch = next_hitch;
      auto& step = lead_precomputed_steps_.back();
      step.has_trailer = true;
      step.trailer_box = pnc::Box2d(hitch - pnc::Vec2d::CreateUnitVec2d(trailer_theta) * (trailer_length / 2.0),
                                    trailer_theta, trailer_length, trailer_width);
    }

    // Advance for the next iteration.
    current_state = next_state;
    sl_boundary_pre = sl_boundary;
  //   current_pt = next_pt;
  }
  AINFO << "[EUDM/ForwardSim] PrecomputeLeadVehicle: " << lead_precomputed_steps_.size()
        << " steps for lead vehicle " << lead_id;
  if (FLAGS_enable_eudm_debug_print) {
    for (size_t pi = 0; pi < lead_precomputed_steps_.size(); ++pi) {
      const auto& step = lead_precomputed_steps_[pi];
      AINFO << "[EUDM/ForwardSim] PRECOMPUTED_LEAD_TRAJ " << lead_id << " " << step.pt.path_point().x() << " "
            << step.pt.path_point().y() << " " << step.pt.path_point().theta() << " " << step.pt.v() << " "
            << step.pt.a() << " " << step.pt.delta() << " " << step.pt.relative_time() << " "
            << step.pt.path_point().s() << " box_cx=" << step.bounding_box.center().x() << " box_cy="
            << step.bounding_box.center().y() << " box_h=" << step.bounding_box.heading() << " box_l="
            << step.bounding_box.length() << " box_w=" << step.bounding_box.width() << " sl_s="
            << step.sl_boundary.start_s() << "," << step.sl_boundary.end_s() << " sl_l=" << step.sl_boundary.start_l()
            << "," << step.sl_boundary.end_l() << " step=" << pi;
    }
  }
  return !lead_precomputed_steps_.empty();
}
void ForwardSimulation::ApplyVirtualObstacle(const DcpAction& action, const CandidateTrajectoryPoint& ego_pt,
                                             Frame* const frame, std::pair<std::string, LonState>* leading_vehicle) {
  // The virtual obstacle only affects the ego, only under PLATOON_FOLLOWING and only while the longitudinal
  // behavior is CONSERVATIVE.
  if (leading_vehicle == nullptr || !active_virtual_obstacle_.valid || 
      action.lat_action() != EudmLatAction::PLATOON_FOLLOWING ||
      action.lon_action() != EudmLonAction::CONSERVATIVE) return;

  const VirtualObstacle& virtual_obstacle = active_virtual_obstacle_;
  const double t_now = ego_pt.relative_time();
  // The virtual obstacle is considered only before the recorded collision time; afterwards it is dropped.
  if (t_now >= virtual_obstacle.t_active_until) return;
  // Measure the gap from the ego's front bumper (tractor box).
  const pnc::Box2d ego_box = pnc::TruckHelper::TractorBox(ego_pt.path_point());
  const pnc::Box2d vobs_box(virtual_obstacle.x, virtual_obstacle.y, virtual_obstacle.theta,
                            virtual_obstacle.length, virtual_obstacle.width);
  // Project both boxes onto the platoon leader ref line for the longitudinal gap: more
  // relevant than heading-based distance when ego and obstacle follow different paths.
  double gap = std::numeric_limits<double>::max();
  auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
  if (platoon_ref_line != nullptr) {
    planning::SLBoundary ego_sl, vobs_sl;
    if (platoon_ref_line->reference_line().GetSLBoundaryFast(ego_box, &ego_sl) &&
        platoon_ref_line->reference_line().GetSLBoundaryFast(vobs_box, &vobs_sl)) {
      gap = vobs_sl.start_s() - ego_sl.end_s();
    }
  }
  if (gap >= std::numeric_limits<double>::max() * 0.5) return;
  gap = gap - 3;
  // Compute the CACC-like desired acceleration for each leading-vehicle candidate.
  // The ego would need to decelerate (or accelerate) to follow each one;
  // the candidate that demands smaller acceleration (more restrictive) wins and becomes the ego's effective leading
  // vehicle.
  const double ego_v = ego_pt.v();
  // 虚拟障碍车的速度已在 RecordPlatoonCollision 按碰撞步 ego 航向投影定稿。
  // （不再在此处用碰撞时刻的 theta 快照对当前推演步 ego 航向逐步投影——拐弯时 cos(Δθ)
  // 可能变负，会造出负的虚拟前车速度，导致提前重刹。）
  const double ego_heading = ego_pt.path_point().theta();
  const double vobs_proj_a = virtual_obstacle.a < 0.0 ? virtual_obstacle.a
                                                      : virtual_obstacle.a * std::cos(pnc::NormalizeAngle(virtual_obstacle.theta - ego_heading));
  // 投影纵向速度下限 -0.5 m/s：投影仍为较负值时不造“假倒车前车”，把速度差项钳在可接受范围。
  constexpr double kVobsVelLowerBound = -0.5;
  const double vobs_v = std::fmax(virtual_obstacle.v, kVobsVelLowerBound);
  double platoon_thw;
  if (LeadVehicle::Instance()->is_valided() && !(*leading_vehicle).first.empty() &&
      (*leading_vehicle).first == LeadVehicle::Instance()->obstacle_ptr()->id()) {
    platoon_thw = PlatoonInstruction::Instance()->command().time_headway();
  } else {
    platoon_thw = 1.0;
  }
  const double platoon_safe_dist = PlatoonInstruction::Instance()->command().min_safe_following_distance();
  auto compute_lead_desired_acc = [&](double gap, double lead_v, double lead_a, double ego_v) -> double {
    constexpr double kPGap = 0.1;  // position error gain (kP)
    constexpr double kDVel = 0.4;  // speed-difference gain (kV)
    constexpr double kFFAcc = 0.9;  // leader acceleration feed-forward (kA)
    const double s_desired = platoon_safe_dist + std::fmax(0.0, ego_v * platoon_thw);
    return kPGap * (gap - s_desired) + kDVel * (lead_v - ego_v) + kFFAcc * lead_a;
  };
  // Virtual obstacle: conditional gains for more conservative response
  // kDVel = 0.5 if ego faster than vobs, else 0.4
  // kPGap = 0.1 if gap > s_desired, else 0.2
  const double vobs_s_desired = platoon_safe_dist + std::fmax(0.0, ego_v * 1.0);
  const double vobs_kP = (gap > vobs_s_desired) ? 0.1 : 0.2;
  const double vobs_kV = (ego_v > vobs_v) ? 0.5 : 0.4;
  const double vobs_desired_acc = vobs_kP * (gap - vobs_s_desired) + vobs_kV * (vobs_v - ego_v) + 0.9 * vobs_proj_a;
  const double lead_desired_acc = compute_lead_desired_acc((*leading_vehicle).second(0), (*leading_vehicle).second(1),
      (*leading_vehicle).second(2), ego_v);
  if (vobs_desired_acc >= lead_desired_acc) return;
  leading_vehicle->first = "vobs_" + virtual_obstacle.obst_id;
  leading_vehicle->second = LonState(gap, vobs_v, vobs_proj_a);
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/VirtualObs] apply ego leading <- " << leading_vehicle->first << " t_now=" << t_now
          << " t_active_until=" << virtual_obstacle.t_active_until << " gap=" << gap << " v="
          << vobs_v << " a=" << vobs_proj_a;
  }
}

bool ForwardSimulation::FindLeadVehicleOnBorrowPath(
    const CandidateTrajectoryPoint& initial_point,
    const std::vector<pnc::PathPoint>& borrow_path,
    const std::string& borrow_target_id,
    std::pair<std::string, LonState>* const leading_vehicle) {
  if (borrow_path.size() < 2) {
    return false;
  }

  // 自车 box 投影到借道轨迹
  pnc::Box2d ego_box =
      pnc::TruckStateProvider::is_trailer_jointed()
          ? pnc::TruckHelper::TractorTrailerBox(initial_point.path_point())
          : pnc::TruckHelper::TractorBox(initial_point.path_point());
  SLBoundary ego_sl_boundary;
  if (!BoxSLBoundaryOnPath(borrow_path, ego_box, &ego_sl_boundary)) {
    return false;
  }

  // 跨所有 obstacle group 找沿借道轨迹纵向距离最近的前方车辆，
  // 每个障碍物的 bounding box 投影到借道轨迹折线上，横向重叠判定基于
  // 投影后的 l 区间。
  double kLatRange = 0.2;

  double min_longi_dist = std::numeric_limits<double>::max();
  bool found = false;
  // 领航车单独记录，仅在没有任何其它前车时兜底（[FindLeadVehicleOnBorrowPath]
  // 的其余筛选只保证领航车不被排除）。
  bool found_lead = false;
  double lead_min_longi_dist = std::numeric_limits<double>::max();
  std::string lead_id;
  LonState lead_lon_state(1e6, 0.0, 0.0);
  for (const auto& kv : obstacle_groups_) {
    for (const auto& obs : kv.second) {
      if (obs.is_ego) continue;
      // 待 borrow 的目标车不作为沿借道轨迹的前车，直接跳过。
      if (!borrow_target_id.empty() && obs.obst_id == borrow_target_id) {
        continue;
      }
      // 障碍物 box 投影到借道轨迹折线。
      SLBoundary obs_sl_on_path;
      if (!BoxSLBoundaryOnPath(borrow_path, obs.bounding_box,
                               &obs_sl_on_path)) {
        continue;
      }
      double longi_dist = obs_sl_on_path.start_s() - ego_sl_boundary.end_s();
      double longi_dist_end = obs_sl_on_path.end_s() - ego_sl_boundary.end_s();
      // 纯纵向"在前方"过滤：障碍物前缘沿借道轨迹的投影须在自车后缘前方
      // 0.3m 外（领航车豁免）。
      if (!obs.is_lead_vehicle && longi_dist_end <= 0.3) continue;
      // 必须判断横向是否重叠：障碍物与自车沿借道轨迹的投影 l 区间比较，
      // 边缘间隙超过 kLatRange 的不作为前车；锥桶放宽 -0.4m、领航车豁免
      // （与模板一致）。不做 box 几何判断（无 IsObstacleInFront/侧障碍过滤）。
      double overlap = std::min(obs_sl_on_path.end_l(), ego_sl_boundary.end_l()) -
                 std::max(obs_sl_on_path.start_l(), ego_sl_boundary.start_l());
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] FindLeadVehicleOnBorrowPath: obs="
        << obs.obst_id << " longi_dist=" << longi_dist
        << " overlap=" << overlap;
      }
      double lateral_gap = overlap > 0.0 ? 0.0 : -overlap;   // 0=重叠，>0=边缘间隙
      const double obs_lat_range =
          (obs.sub_type == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
           obs.sub_type == pnc::PerceptionObstacle::ST_OTHER_CONE)
              ? -0.4 : kLatRange;
      if (!obs.is_lead_vehicle && lateral_gap > obs_lat_range) continue;
      // 若障碍物航向与自车航向差 > 80°，将其速度投影到借道轨迹切线方向。
      double leading_v = obs.pt.v();
      const double heading_diff = std::fabs(pnc::NormalizeAngle(
          obs.pt.path_point().theta() - initial_point.path_point().theta()));
      if (heading_diff > 80.0 * M_PI / 180.0) {
        const double path_heading =
            PathHeadingAtS(borrow_path, obs_sl_on_path.start_s());
        leading_v = obs.pt.v() * std::cos(
            pnc::NormalizeAngle(obs.pt.path_point().theta() - path_heading));
      }
      if (obs.is_lead_vehicle) {
        // 领航车单独记录（多辆取纵向最近），收尾强制选为前车。
        if (longi_dist < lead_min_longi_dist) {
          lead_min_longi_dist = longi_dist;
          lead_id = obs.obst_id;
          lead_lon_state = LonState(longi_dist, leading_v, obs.pt.a());
          found_lead = true;
        }
      } else if (longi_dist < min_longi_dist) {
        min_longi_dist = longi_dist;
        leading_vehicle->first = obs.obst_id;
        leading_vehicle->second = LonState(longi_dist, leading_v, obs.pt.a());
        found = true;
      }
    }
  }

  // 领航车只作兜底：未找到其它前车时才用它。领航车沿借道路径的投影距离可能远在
  // 数十米外（自车借道期间本就偏离领航车道），若无条件覆盖，会忽略物理压在借道
  // 路径上的更近障碍（如静止车），导致对该障碍完全不减速。
  if (found_lead && !found) {
    leading_vehicle->first = lead_id;
    leading_vehicle->second = lead_lon_state;
    found = true;
  }

  if (found) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] FindLeadVehicleOnBorrowPath: found obst="
      << leading_vehicle->first << " dist=" << leading_vehicle->second(0)
      << (leading_vehicle->first == lead_id ? " reason=lead_vehicle_fallback" : "");
    }
  } else {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] FindLeadVehicleOnBorrowPath: no found";
    }
  }
  return found;
}

double ForwardSimulation::LeadSimSpeed() const {
  if (!LeadVehicle::Instance()->is_valided() || LeadVehicle::Instance()->obstacle_ptr() == nullptr) return -1.0;
  const std::string lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
  for (const auto& kv : obstacle_groups_) {
    for (const auto& obs : kv.second) {
      if (obs.is_lead_vehicle && !obs.is_ego && obs.obst_id == lead_id) return obs.pt.v();
    }
  }
  return -1.0;
}

double ForwardSimulation::CapAccByLeadSpeed(double v, double acc, double lead_v, double dt) {
  if (acc <= 0.0 || lead_v < 0.0 || dt <= 0.0) return acc;
  return std::min(acc, std::max(0.0, (lead_v - v) / dt));
}

}  // namespace planning
}  // namespace deepway
