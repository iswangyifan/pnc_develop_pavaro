/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/eudm/key_scenarios/lane_follow_key_scenarios.h"

#include <cmath>
#include <map>
#include <unordered_map>

#include "common/logger/logger.h"
#include "common/math/vec2d.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/util/truck_helper.h"
#include "platoon/platoon_instruction.h"
#include "tasks/deciders/eudm/forward_simulation/forward_simulation.h"

namespace deepway {
namespace planning {

namespace {
// EUDM 只处理车/两轮车/行人/锥桶，其余（护栏、标牌、occ 类）直接跳过。
bool IsHandledSubType(pnc::PerceptionObstacle::SubType sub_type) {
  switch (sub_type) {
    case pnc::PerceptionObstacle::ST_UNKNOWN:
    case pnc::PerceptionObstacle::ST_CAR:
    case pnc::PerceptionObstacle::ST_LIGHT_TRUCK:
    case pnc::PerceptionObstacle::ST_TOW_TRUCK:
    case pnc::PerceptionObstacle::ST_TRAILER:
    case pnc::PerceptionObstacle::ST_FREIGHT_HAULER:
    case pnc::PerceptionObstacle::ST_ENGINEERING_TRUCK:
    case pnc::PerceptionObstacle::ST_BUS:
    case pnc::PerceptionObstacle::ST_FIRE_ENGINE:
    case pnc::PerceptionObstacle::ST_NONSTANDARD_VEHICLE:
    case pnc::PerceptionObstacle::ST_MOTORCYCLE:
    case pnc::PerceptionObstacle::ST_TRICYCLE:
    case pnc::PerceptionObstacle::ST_PEDESTRIAN:
    case pnc::PerceptionObstacle::ST_CART:
    case pnc::PerceptionObstacle::ST_TRAFFIC_CONE:
    case pnc::PerceptionObstacle::ST_OTHER_CONE:
      return true;
    default:
      return false;
  }
}
}  // namespace

LaneFollowKeyScenarios::LaneFollowKeyScenarios(
    const KeyScenariosConfig& config, 
    const std::shared_ptr<PlanningInternal>& internal)
    : KeyScenarios(config, internal) {}

bool LaneFollowKeyScenarios::Generate(Frame* const frame) {
  key_scenarios_.clear();
  CalculateAreaScope(frame);
  frame->AssignObstaclesToLane();
  FilterObstacles(frame);

  CalculateDesiredSpeed(frame);
  std::tuple<bool, bool, bool, bool> ego_policy;
  if (!PickEgoPolicy(frame, &ego_policy)) {
    return false;
  }
  if (!std::get<0>(ego_policy) && 
      !std::get<1>(ego_policy) && 
      !std::get<2>(ego_policy) &&
      !std::get<3>(ego_policy)) {
    AERROR << "Not get any ego policy.";
    return false;
  }

  // For ego lane change left
  if (std::get<0>(ego_policy)) {
    GetLaneChangeLeftScenarios(frame);
  }

  // For ego lane keep / nudge
  if (std::get<1>(ego_policy)) {
    GetLaneKeepScenarios(frame);
  }

  // For ego lane keep right
  if (std::get<2>(ego_policy)) {
    GetLaneChangeRightScenarios(frame);
  }

  if (std::get<3>(ego_policy)) {
    GetPlatoonFollowScenarios(frame);
  }

  SetEudmKeyScenarios(frame);
  return true;
}

void LaneFollowKeyScenarios::CalculateAreaScope(Frame* const frame) {
  double ego_speed = pnc::TruckStateProvider::speed();
  double a_max = pnc::TruckConfigProvider::GetConfig().
             tractor_config().max_acceleration();
  s_front_ = config_.lon_min() + ego_speed * config_.horizon() * 2 
      + 0.5 * a_max * config_.horizon() * config_.horizon() * 4 + 2.0;
  s_back_ = -config_.lon_min() - 1.2 * ego_speed * config_.horizon();

  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] CalculateAreaScope config: lon_min=" << config_.lon_min()
    << " horizon=" << config_.horizon()
    << " ego_speed=" << ego_speed << " a_max=" << a_max
    << " -> s_front=" << s_front_ << " s_back=" << s_back_;
  }
  ego_back_edge_to_center_ = pnc::TruckConfigProvider::GetConfig().
      tractor_config().back_edge_to_center();
  if (pnc::TruckStateProvider::is_trailer_jointed()) {
    ego_back_edge_to_center_ += pnc::TruckConfigProvider::GetConfig().trailer_config().length();
  }

  ego_s_on_lanes_.clear();
  const auto& ref_line_infos = frame->GetReferenceLineInfos();
  for (const auto& reference_line_info : ref_line_infos) {
    const auto& sl_boundary = reference_line_info->tractor_sl_boundary();
    const std::string& id = reference_line_info->reference_line().id();
    double s = (sl_boundary.start_s() + sl_boundary.end_s()) / 2.0;
    ego_s_on_lanes_[id] = s;
  }

  filtered_lane_ids_.clear();
  if (!frame->ego_lane_id().empty()) {
    filtered_lane_ids_.insert(frame->ego_lane_id());
    // AINFO << "[EUDM/KeyScenarios]   ego_lane_id: " << frame->ego_lane_id();
  }
  if (frame->GetLeftReferenceLineInfo()) {
    const std::string& id = frame->GetLeftReferenceLineInfo()->reference_line().id();
    filtered_lane_ids_.insert(id);
    // AINFO << "[EUDM/KeyScenarios]   left_lane_id: " << id;
  }
  if (frame->GetRightReferenceLineInfo()) {
    const std::string& id = frame->GetRightReferenceLineInfo()->reference_line().id();
    filtered_lane_ids_.insert(id);
    // AINFO << "[EUDM/KeyScenarios]   right_lane_id: " << id;
  }
  if (frame->GetLeftLeftReferenceLineInfo()) {
    const std::string& id = frame->GetLeftLeftReferenceLineInfo()->reference_line().id();
    filtered_lane_ids_.insert(id);
    // AINFO << "[EUDM/KeyScenarios]   left_left_lane_id: " << id;
  }
  if (frame->GetRightRightReferenceLineInfo()) {
    const std::string& id = frame->GetRightRightReferenceLineInfo()->reference_line().id();
    filtered_lane_ids_.insert(id);
    // AINFO << "[EUDM/KeyScenarios]   right_right_lane_id: " << id;
  }
  if (frame->GetPlatoonLeaderReferenceLineInfo()) {
    const std::string& id = frame->GetPlatoonLeaderReferenceLineInfo()->reference_line().id();
    filtered_lane_ids_.insert(id);
    // AINFO << "[EUDM/KeyScenarios]   platoon_leader_lane_id: " << id;
  }

}

void LaneFollowKeyScenarios::FilterObstacles(Frame* const frame) {
  filtered_obstcles_.clear();
  if (FLAGS_enable_eudm_debug_print) {
    int non_occ_count = 0;
    for (auto* obstacle : frame->obstacles()) {
      if (!obstacle->is_occ()) {
        ++non_occ_count;
      }
    }
    AINFO << "[EUDM/KeyScenarios] FilterObstacles input: " << frame->obstacles().size()
    << " total, " << non_occ_count << " non-OCC obstacles";
    for (auto* obstacle : frame->obstacles()) {
      if (FLAGS_enable_eudm_debug_print) {
       AINFO << "[EUDM/KeyScenarios]   obstacle: " << obstacle->id()
        << " is_occ=" << obstacle->is_occ();
      }
    }
  }
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] FilterObstacles ego_lane_id: " << frame->ego_lane_id();
  }
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] FilterObstacles filtered_lane_ids:";
    for (const auto& id : filtered_lane_ids_) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/KeyScenarios]   lane_id: " << id;
      }
    }
  }
  const Obstacle* leader_obstacle = nullptr;
  double leader_s = 200.0;
  auto ego_ref_line = frame->FindReferenceLineInfoById(frame->ego_lane_id());
  if (ego_ref_line != nullptr) {
    // 将自车前边缘两个角点投影到参考线，若最近距离超出车道则回退
    const auto& ego_pp = frame->planning_start_point().path_point();
    pnc::Box2d ego_box = pnc::TruckStateProvider::is_trailer_jointed()
        ? pnc::TruckHelper::TractorTrailerBox(ego_pp)
        : pnc::TruckHelper::TractorBox(ego_pp);
    const auto& corners = ego_box.corners();
    // corner[0] = front-left, corner[3] = front-right
    const pnc::Vec2d& front_left = corners[0];
    const pnc::Vec2d& front_right = corners[3];
    pnc::SLPoint sl_fl, sl_fr;
    double min_l = std::numeric_limits<double>::max();
    if (ego_ref_line->reference_line().XYToSL(front_left, &sl_fl)) {
      min_l = std::min(min_l, std::abs(sl_fl.l()));
    }
    if (ego_ref_line->reference_line().XYToSL(front_right, &sl_fr)) {
      min_l = std::min(min_l, std::abs(sl_fr.l()));
    }
    if (min_l > ego_ref_line->reference_line().lane_width()) {
      ego_ref_line = nullptr;
    }
  }
  if (ego_ref_line == nullptr) {
    const auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
    if (platoon_ref_line != nullptr) {
      ego_ref_line = platoon_ref_line;
    }
  }

  // Get lead vehicle info from LeadVehicle singleton (V2V), not from frame->obstacles()
  if (LeadVehicle::Instance()->is_valided()) {
    leader_obstacle = LeadVehicle::Instance()->obstacle_ptr().get();
    // current_path_point().s() is invalid, convert x,y to s on ego lane
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/KeyScenarios] FilterObstacles ego_ref_line by ego_lane_id: "
      << (ego_ref_line ? ego_ref_line->reference_line().id() : "null");
    }
    if (ego_ref_line != nullptr && leader_obstacle != nullptr) {
      const auto& leader_obst = leader_obstacle->perception_obstacle();
      pnc::Box2d leader_box(leader_obst.position().x(),
                            leader_obst.position().y(),
                            leader_obst.heading(),
                            leader_obst.length(),
                            leader_obst.width());
      SLBoundary leader_sl_boundary;
      if (ego_ref_line->reference_line().GetSLBoundary(leader_box,
                                                       &leader_sl_boundary)) {
        double ego_end_s = ego_ref_line->tractor_sl_boundary().end_s();
        leader_s = leader_sl_boundary.start_s() - ego_end_s;
      }
    }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/KeyScenarios] FilterObstacles lead_vehicle from singleton: vehicle_id="
      << LeadVehicle::Instance()->vehicle_id()
      << " s=" << leader_s
      << " lane_id=" << LeadVehicle::Instance()->lane_id()
      << " lane_change_dir=" << LeadVehicle::Instance()->lane_change_direction();
    }
    if (leader_obstacle != nullptr) {
      filtered_obstcles_[leader_obstacle->id()] = leader_obstacle;
    }
  } else {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/KeyScenarios] FilterObstacles LeadVehicle singleton: not valid";
    }
  }

  // farther_than_leader 过滤改用领航参考线（frame->GetPlatoonLeaderReferenceLineInfo()）上的纵向投影距离：
  // 急弯/变道时自车道投影的 s 不反映编队纵向关系。领航线缺失或盒体投影失败时回退自车道口径（platoon_dist_valid=false）。
  const auto platoon_line_dist = frame->GetPlatoonLeaderReferenceLineInfo();
  bool platoon_dist_valid = false;
  double ego_end_s_on_platoon = 0.0;
  double leader_s_on_platoon = leader_s;
  if (platoon_line_dist != nullptr && LeadVehicle::Instance()->is_valided() &&
      LeadVehicle::Instance()->obstacle_ptr() != nullptr) {
    // 自车盒体与上方 ego_ref_line 回退检查（frame->planning_start_point + 挂车拼接三元选盒）保持同一口径。
    const auto& ego_pp = frame->planning_start_point().path_point();
    pnc::Box2d ego_box_pl = pnc::TruckStateProvider::is_trailer_jointed()
        ? pnc::TruckHelper::TractorTrailerBox(ego_pp)
        : pnc::TruckHelper::TractorBox(ego_pp);
    const auto& leader_obst_pl = LeadVehicle::Instance()->obstacle_ptr()->perception_obstacle();
    pnc::Box2d leader_box_pl(leader_obst_pl.position().x(),
                             leader_obst_pl.position().y(),
                             leader_obst_pl.heading(),
                             leader_obst_pl.length(),
                             leader_obst_pl.width());
    SLBoundary ego_sl_pl;
    SLBoundary leader_sl_pl;
    if (platoon_line_dist->reference_line().GetSLBoundary(ego_box_pl, &ego_sl_pl) &&
        platoon_line_dist->reference_line().GetSLBoundary(leader_box_pl, &leader_sl_pl)) {
      ego_end_s_on_platoon = ego_sl_pl.end_s();
      leader_s_on_platoon = std::max(0.0, leader_sl_pl.start_s() - ego_end_s_on_platoon);
      platoon_dist_valid = true;
    }
  }

  for (auto* obstacle : frame->obstacles()) {
    // Skip OCC obstacles
    if (obstacle->is_occ()) {
      continue;
    }
    // Skip obstacles already in filtered_obstcles_ (e.g. lead vehicle from V2V)
    if (filtered_obstcles_.find(obstacle->id()) != filtered_obstcles_.end()) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/KeyScenarios] FilterObstacles skip obstacle: " << obstacle->id()
              << " reason: already_in_filtered_obstcles";
      }
      continue;
    }
    
    if (!IsHandledSubType(obstacle->perception_obstacle().sub_type())) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/KeyScenarios] FilterObstacles skip obstacle: " << obstacle->id()
        << " reason: unhandled_sub_type"
        << " sub_type=" << obstacle->perception_obstacle().sub_type();
      }
      continue;
    }

    ProjectInfo project_info = obstacle->nearest_project_info();
    // Project obstacle onto ego_ref_line for consistent coordinate system
    double obs_rel_s = 0.0;
    double obs_rel_s_back = 0.0;
    if (ego_ref_line != nullptr) {
      // Project obstacle's bounding box onto ego's reference line
      pnc::Box2d obs_box(obstacle->perception_obstacle().position().x(),
                         obstacle->perception_obstacle().position().y(),
                         obstacle->perception_obstacle().heading(),
                         obstacle->perception_obstacle().length(),
                         obstacle->perception_obstacle().width());
      SLBoundary obs_sl_on_ego;
      if (ego_ref_line->reference_line().GetSLBoundary(obs_box, &obs_sl_on_ego)) {
        const auto& ego_sl = ego_ref_line->tractor_sl_boundary();
        double ego_end_s = ego_sl.end_s();
        double ego_start_s = ego_sl.start_s();
        if (pnc::TruckStateProvider::is_trailer_jointed()) {
          ego_start_s -= pnc::TruckConfigProvider::GetConfig()
                             .trailer_config()
                             .length();
        }
        obs_rel_s = obs_sl_on_ego.start_s() - ego_end_s;       // front check
        obs_rel_s_back = obs_sl_on_ego.start_s() - ego_start_s; // back check
      } else {
        // Fallback: use obstacle's own sl_boundary and ego center
        obs_rel_s = obstacle->sl_boundary().start_s() -
                    ego_s_on_lanes_[project_info.lane_id];
        obs_rel_s_back = obs_rel_s;
      }
    }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << " obs_rel_s=" << obs_rel_s << " obs_rel_s_back=" << obs_rel_s_back
            << " s_front=" << s_front_ << " s_back=" << s_back_;
    }
            
     // Ensure s_front_ covers at least the lead vehicle distance
    if (obs_rel_s > std::max(s_front_, leader_s) || obs_rel_s_back < s_back_) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/KeyScenarios] FilterObstacles skip obstacle: " << obstacle->id() << " reason: out_of_range";
      }
      continue;
    }

    if (!frame->ego_lane_id().empty() &&
        obstacle->nearest_project_info().lane_id == frame->ego_lane_id()) {
      filtered_obstcles_[obstacle->id()] = obstacle;
      continue;
    }

    if (!IsOnAttentionLanes(obstacle, obstacle->project_infos(), filtered_lane_ids_, frame)) {
      // Additionally check with box-based FrontDistanceAlongHeading: skip
      // only if the obstacle is beyond s_front_ ahead of the ego.
      pnc::PathPoint ego_pp;
      ego_pp.set_x(pnc::TruckStateProvider::tractor_x());
      ego_pp.set_y(pnc::TruckStateProvider::tractor_y());
      ego_pp.set_theta(pnc::TruckStateProvider::tractor_heading());
      pnc::Box2d ego_box = pnc::TruckStateProvider::is_trailer_jointed()
          ? pnc::TruckHelper::TractorTrailerBox(ego_pp)
          : pnc::TruckHelper::TractorBox(ego_pp);
      pnc::Box2d obs_box(
          obstacle->perception_obstacle().position().x(),
          obstacle->perception_obstacle().position().y(),
          obstacle->perception_obstacle().heading(),
          obstacle->perception_obstacle().length(),
          obstacle->perception_obstacle().width());
      double front_dist = FrontDistanceAlongHeading(ego_box, obs_box);
      bool is_in_front = IsObstacleInFront(ego_box, obs_box, 0.0);
      if (front_dist > std::min(s_front_, leader_s) || !is_in_front) {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/KeyScenarios] FilterObstacles skip obstacle: " << obstacle->id() << " reason: not_on_attention_lanes"
          << " nearest_lane=" << obstacle->nearest_project_info().lane_id;
        }
        continue;
      }
    }

    // For non-ego-lane obstacles, skip if farther than platoon leader
    // 例外：速度 < 0.5 或速度 < 领航车速度-5 或静态、且非锥桶的目标（领航车可能正绕过它们）不 continue，保留为关键目标。
    // 比较距离改为领航参考线上的纵向投影（obs 尾缘 − 自车牵引车头缘）；领航线投影不可用时回退自车道 obs_rel_s。
    double obs_rel_s_cmp = obs_rel_s;
    if (platoon_dist_valid) {
      pnc::Box2d obs_box_pl(obstacle->perception_obstacle().position().x(),
                            obstacle->perception_obstacle().position().y(),
                            obstacle->perception_obstacle().heading(),
                            obstacle->perception_obstacle().length(),
                            obstacle->perception_obstacle().width());
      SLBoundary obs_sl_pl;
      if (platoon_line_dist->reference_line().GetSLBoundary(obs_box_pl, &obs_sl_pl)) {
        obs_rel_s_cmp = obs_sl_pl.start_s() - ego_end_s_on_platoon;
      }
    }
    if (LeadVehicle::Instance()->is_valided() && obs_rel_s_cmp > leader_s_on_platoon + 4.0) {
      const bool is_cone = (obstacle->perception_obstacle().sub_type() == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
                            obstacle->perception_obstacle().sub_type() == pnc::PerceptionObstacle::ST_OTHER_CONE);
      if (!((obstacle->speed() < 0.5 || obstacle->speed() < LeadVehicle::Instance()->speed() - 5.0 ||
             obstacle->is_static()) && !is_cone)) {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/KeyScenarios] FilterObstacles skip obstacle: " << obstacle->id() << " reason: farther_than_leader"
          << " obs_rel_s=" << obs_rel_s_cmp << " leader_s=" << leader_s_on_platoon
          << " on_platoon_line=" << platoon_dist_valid
          << " platoon_line_id=" << (platoon_line_dist ? platoon_line_dist->reference_line().id() : "null")
          << " ego_ref_line_id=" << (ego_ref_line ? ego_ref_line->reference_line().id() : "null");
        }
        continue;
      }
    }
   
    filtered_obstcles_[obstacle->id()] = obstacle;
  }

  FilterObstaclesBackofEgo(frame);

  // Remove the estimator state for obstacles that are no longer included in
  // the current filtered_obstcles_, so obstacle_acc_estimators_ stays in sync
  // with the filtered obstacles and does not grow unboundedly.
  for (auto it = obstacle_acc_estimators_.begin();
       it != obstacle_acc_estimators_.end();) {
    if (filtered_obstcles_.find(it->first) == filtered_obstcles_.end()) {
      it = obstacle_acc_estimators_.erase(it);
    } else {
      ++it;
    }
  }

  // Same for the target-lane latches.
  for (auto it = target_lane_latches_.begin();
       it != target_lane_latches_.end();) {
    if (filtered_obstcles_.find(it->first) == filtered_obstcles_.end()) {
      it = target_lane_latches_.erase(it);
    } else {
      ++it;
    }
  }

  // Estimate each filtered obstacle's acceleration ONCE per frame here.
  // ConstructKeyObstacle is called multiple times for the same obstacle (once
  // per scenario), so the per-obstacle estimator state must not be updated
  // inside ConstructKeyObstacle; downstream only reads the pre-computed value.
  estimated_obstacle_acc_.clear();
  double measure_time = frame->GetPredictionMeasurementTime();
  if (measure_time <= 0.0) {
    measure_time = frame->planning_start_time();
  }
  for (const auto& obs : filtered_obstcles_) {
    // Skip the platoon leader: its acceleration comes from V2V directly and
    // must keep the raw perceived value, not the velocity-diff estimate.
    if (leader_obstacle != nullptr && obs.first == leader_obstacle->id()) {
      continue;
    }
    estimated_obstacle_acc_[obs.first] =
        EstimateKeyObstacleAcc(obs.second, measure_time);
  }

  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] FilterObstacles: " << filtered_obstcles_.size() << " obstacles";
  }
  for (const auto& obs : filtered_obstcles_) {
    auto est_iter = estimated_obstacle_acc_.find(obs.first);
    const double est_a = (est_iter == estimated_obstacle_acc_.end())
                             ? obs.second->acceleration()
                             : est_iter->second;
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/KeyScenarios]   obstacle: " << obs.first
      << " is_static=" << obs.second->is_static()
      << " v=" << obs.second->speed()
      << " estimated_a=" << est_a;
    }
  } 
}

void LaneFollowKeyScenarios::FilterObstaclesBackofEgo(
    Frame* const frame) {
  if (filtered_obstcles_.empty()) {
    return;
  }

  if (!frame->ego_lane_id().empty()) {
    FilterObstaclesBackofEgoOnLane(frame->ego_lane_id());
  }
  if (frame->GetLeftReferenceLineInfo()) {
    FilterObstaclesBackofEgoOnLane(
        frame->GetLeftReferenceLineInfo()->reference_line().id());
  }
  if (frame->GetRightReferenceLineInfo()) {
    FilterObstaclesBackofEgoOnLane(
        frame->GetRightReferenceLineInfo()->reference_line().id());
  }
  if (frame->GetLeftLeftReferenceLineInfo()) {
    FilterObstaclesBackofEgoOnLane(
      frame->GetLeftLeftReferenceLineInfo()->reference_line().id());
  }
  if (frame->GetRightRightReferenceLineInfo()) {
    FilterObstaclesBackofEgoOnLane(
      frame->GetRightRightReferenceLineInfo()->reference_line().id());
  }
  if (!frame->ego_lane_id().empty()) {
    FilterObstaclesBackofEgoOnNoLane(frame->ego_lane_id(), Direction::LEFT);
    FilterObstaclesBackofEgoOnNoLane(frame->ego_lane_id(), Direction::RIGHT);
  }
}

void LaneFollowKeyScenarios::FilterObstaclesBackofEgoOnLane(
    const std::string& lane_id) {
  if (filtered_obstcles_.empty()) {
    return;
  }

  std::map<double, std::string> sorted_obstacles;
  for (const auto& obstacle : filtered_obstcles_) {
    double s;
    if (!PositionObstacleOnLane(lane_id, obstacle.second->project_infos(), &s)) {
      continue;
    }
    s = s - ego_s_on_lanes_[lane_id] + obstacle.second->length() / 2 + ego_back_edge_to_center_;
    if (obstacle.second->nearest_project_info().lane_id == lane_id && 
        IsObstacleOnLane(lane_id, obstacle.second->project_infos()) &&
        s < pnc::kMathEpsilon) {
      sorted_obstacles.insert({s, obstacle.first});
    }
  }
  if (!sorted_obstacles.empty()) {
    sorted_obstacles.erase(std::prev(sorted_obstacles.end()));
  }
  for (const auto& obs : sorted_obstacles) {
    if (filtered_obstcles_.find(obs.second) != filtered_obstcles_.end()) {
      filtered_obstcles_.erase(obs.second);
    }
  }
}

void LaneFollowKeyScenarios::FilterObstaclesBackofEgoOnNoLane(
    const std::string& lane_id,
    const Direction& direction) {
  if (filtered_obstcles_.empty()) {
    return;
  }

  std::map<double, std::string> sorted_obstacles;
  for (const auto& obstacle : filtered_obstcles_) {
    if (!obstacle.second->project_infos().empty()) {
      continue;
    }
    if (obstacle.second->nearest_project_info().lane_id != lane_id) {
      continue;
    }
    
    double s = obstacle.second->nearest_project_info().s;
    double l = obstacle.second->nearest_project_info().l;
    s = s - ego_s_on_lanes_[lane_id] + obstacle.second->length() / 2 + ego_back_edge_to_center_;
    if (s < pnc::kMathEpsilon && 
        ((direction == Direction::LEFT && l > pnc::kMathEpsilon) ||
         (direction == Direction::RIGHT && l < pnc::kMathEpsilon))) {
      sorted_obstacles.insert({s, obstacle.first});
    }
  }
  if (!sorted_obstacles.empty()) {
    sorted_obstacles.erase(std::prev(sorted_obstacles.end()));
  }
  for (const auto& obs : sorted_obstacles) {
    if (filtered_obstcles_.find(obs.second) != filtered_obstcles_.end()) {
      filtered_obstcles_.erase(obs.second);
    }
  }
}

bool LaneFollowKeyScenarios::PositionObstacleOnLane(
    const std::string& lane_id,
    const std::vector<ProjectInfo>& project_infos,
    double* const s) {
  for (const auto& pi : project_infos) {
    if (pi.lane_id == lane_id) {
      *s = pi.s;
      return true;
    }
  }
  return false;
}

bool LaneFollowKeyScenarios::IsOnAttentionLanes(
    const Obstacle* obstacle,
    const std::vector<ProjectInfo>& project_infos,
    const std::unordered_set<std::string>& attention_lane_ids,
    Frame* const frame) {
   //AINFO << "[EUDM/KeyScenarios] IsOnAttentionLanes_end ";     
  for (const auto& pi : project_infos) {
    if (attention_lane_ids.count(pi.lane_id)) {
  //AINFO << "[EUDM/KeyScenarios] attention_lane_ids.count "; 
      return true;
    }
  }

  // If project_infos is empty, check if the obstacle's prediction trajectory
  // intersects with the platoon leader's reference line (follow reference line).
  if (project_infos.empty() && obstacle != nullptr && frame != nullptr) {
    auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
    if (platoon_ref_line != nullptr) {
      const auto& leader_ref_line = platoon_ref_line->reference_line();
      const auto& traj = obstacle->trajectory();
      for (const auto& tp : traj.trajectory_point()) {
        pnc::Box2d obs_box(tp.path_point().x(), tp.path_point().y(),
                           tp.path_point().theta(),
                           obstacle->perception_obstacle().length(),
                           obstacle->perception_obstacle().width());
        SLBoundary obs_sl;
        if (leader_ref_line.GetSLBoundary(obs_box, &obs_sl) &&
            (std::abs(obs_sl.start_l()) < 3.0 ||
             std::abs(obs_sl.end_l()) < 3.0)) {
          return true;
        }
      }
    }
  }
  return false;
}

bool LaneFollowKeyScenarios::IsObstacleOnLane(
    const std::string& lane_id,
    const std::vector<ProjectInfo>& project_infos) {
  for (const auto& pi : project_infos) {
    if (lane_id == pi.lane_id) {
      return true;
    }
  }
  return false;
}

bool LaneFollowKeyScenarios::PickEgoPolicy(
    Frame* const frame,
    std::tuple<bool, bool, bool, bool>* const ego_policy) {
  const EudmData* const euda_data_ptr = frame->eudm_data();
  if (euda_data_ptr == nullptr) {
    AERROR << "Eudm data is nullptr!";
    return false;
  }

  if (euda_data_ptr->action_sequences_size() == 0) {
    AERROR << "Action sequences is empty.";
    return false;
  }

  *ego_policy = std::make_tuple(false, false, false, false);
  for (int i = 0; i < euda_data_ptr->action_sequences_size(); ++i) {
    if (euda_data_ptr->action_sequences(i).main_lat_action() 
            == EudmLatAction::LANE_KEEPING) {
      std::get<1>(*ego_policy) = true;
    } else if (euda_data_ptr->action_sequences(i).main_lat_action() 
                   == EudmLatAction::LANE_CHANGE_LEFT) {
      std::get<0>(*ego_policy) = true;
    } else if (euda_data_ptr->action_sequences(i).main_lat_action() 
                   == EudmLatAction::LANE_CHANGE_RIGHT) {
      std::get<2>(*ego_policy) = true;
    } else if (euda_data_ptr->action_sequences(i).main_lat_action() 
                   == EudmLatAction::PLATOON_FOLLOWING) {
      std::get<3>(*ego_policy) = true;
    }
  }
  return true;
}


bool LaneFollowKeyScenarios::GetLaneKeepScenarios(
    Frame* const frame) {
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] GetLaneKeepScenarios: ";
  }
  std::unordered_set<std::string> interested_lane_ids_;
  if (!frame->ego_lane_id().empty()) {
    interested_lane_ids_.insert(frame->ego_lane_id());
  }
  if (frame->GetLeftReferenceLineInfo()) {
    interested_lane_ids_.insert(
        frame->GetLeftReferenceLineInfo()->reference_line().id());
  }
  if (frame->GetRightReferenceLineInfo()) {
    interested_lane_ids_.insert(
        frame->GetRightReferenceLineInfo()->reference_line().id());
  }
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] interested_lane_ids_end ";
  }
  EudmScenario scenario;
  int id = static_cast<int>(key_scenarios_.size());
  scenario.set_id(id);
  scenario.set_ego_policy_label(EudmLatAction::LANE_KEEPING);
  scenario.set_probability(1.0);

  for (const auto& obs_pair : filtered_obstcles_) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/KeyScenarios] GetLaneKeepScenarios checking obstacle: " << obs_pair.first
      << " nearest_lane=" << obs_pair.second->nearest_project_info().lane_id;
    }
    for (const auto& pi : obs_pair.second->project_infos()) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/KeyScenarios]   projected on lane: " << pi.lane_id;
      }
    }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/KeyScenarios]   interested_lane_ids:";
    }
    for (const auto& id : interested_lane_ids_) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/KeyScenarios]     " << id;
      }
    }
    if (IsOnAttentionLanes(obs_pair.second, obs_pair.second->project_infos(),
                           interested_lane_ids_, frame) ||
        (LeadVehicle::Instance()->is_valided() &&
         obs_pair.second->id() == LeadVehicle::Instance()->obstacle_ptr()->id()) ||
        IsAttentionONLeftLeftLane(frame, obs_pair.second) ||
        IsAttentionONRightRightLane(frame, obs_pair.second) ||
        IsAttentionONNoLane(frame, obs_pair.second)) {
      scenario.add_key_obstacles()->CopyFrom(ConstructKeyObstacle(frame, obs_pair.second));
    }
  }

  double desired_speed = FLAGS_default_cruise_speed;
  if (!frame->ego_lane_id().empty()) {
    auto iter = desired_speed_.find(frame->ego_lane_id());
    if (iter != desired_speed_.end()) {
      desired_speed = iter->second;
    }
  }
  scenario.set_desired_speed(desired_speed); 

  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] LaneKeep: " << scenario.key_obstacles_size() << " obstacles";
  }
  key_scenarios_.push_back(std::move(scenario));
  return true;
}

bool LaneFollowKeyScenarios::GetPlatoonFollowScenarios(
    Frame* const frame) {
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] GetPlatoonFollowScenarios: "
    << "ego_lane_id=" << frame->ego_lane_id();
  }
  if (FLAGS_enable_eudm_debug_print) {
    std::string ref_ids;
    for (const auto& ref_line_info : frame->GetReferenceLineInfos()) {
      ref_ids += ref_line_info->reference_line().id() + " ";
    }
    AINFO << "[EUDM/KeyScenarios] GetPlatoonFollowScenarios: ref_line_ids=" << ref_ids;
  }
  auto lane_change_dir = LeadVehicle::Instance()->lane_change_direction();
  auto platoon_leader_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();

  if (platoon_leader_ref_line == nullptr) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/KeyScenarios] platoon_leader_ref_line: ";
    }
    return GetLaneKeepScenarios(frame);
  }

  // 领航车目标车道（与筛选 key_obstacle 时一致），为空时回退到领航车参考线 id。
  std::string leader_lane_id = platoon_leader_ref_line->reference_line().id();
  if (LeadVehicle::Instance()->is_valided() &&
      LeadVehicle::Instance()->obstacle_ptr() != nullptr) {
    leader_lane_id = ObstacleTargetLaneID(
        frame, LeadVehicle::Instance()->obstacle_ptr().get());
  }
  if (leader_lane_id.empty()) {
    leader_lane_id = platoon_leader_ref_line->reference_line().id();
  }

  // Check leader's lane relative to ego
  bool leader_in_left = false;
  if (frame->GetLeftReferenceLineInfo()) {
    leader_in_left = (frame->GetLeftReferenceLineInfo()->reference_line().id() ==
                      leader_lane_id);
  }
  bool leader_in_right = false;
  if (frame->GetRightReferenceLineInfo()) {
    leader_in_right =
        (frame->GetRightReferenceLineInfo()->reference_line().id() ==
         leader_lane_id);
  }
  bool leader_in_ego =
      (!frame->ego_lane_id().empty() && frame->ego_lane_id() == leader_lane_id);

  if (lane_change_dir == pnc::TurnSignal::TURN_LEFT || leader_in_left) {
    bool success = GetLaneChangeLeftScenarios(frame);
    key_scenarios_.back().set_ego_policy_label(EudmLatAction::PLATOON_FOLLOWING);
    return GetPlatoonFollowScenariosByLeaderRefLine(frame, 2);

  } else if (lane_change_dir == pnc::TurnSignal::TURN_RIGHT || leader_in_right) {
    bool success = GetLaneChangeRightScenarios(frame);
    key_scenarios_.back().set_ego_policy_label(EudmLatAction::PLATOON_FOLLOWING);
    return GetPlatoonFollowScenariosByLeaderRefLine(frame, 2);

  } else if (lane_change_dir == pnc::TurnSignal::TURN_NONE && leader_in_ego) {
    bool success = GetLaneKeepScenarios(frame);
    key_scenarios_.back().set_ego_policy_label(EudmLatAction::PLATOON_FOLLOWING);
    return GetPlatoonFollowScenariosByLeaderRefLine(frame, 2);

  } else if (lane_change_dir == pnc::TurnSignal::TURN_NONE && !frame->ego_lane_id().empty()) {
    bool success = GetLaneKeepScenarios(frame);
    key_scenarios_.back().set_ego_policy_label(EudmLatAction::PLATOON_FOLLOWING);
    return GetPlatoonFollowScenariosByLeaderRefLine(frame, 2);

  }
    // 补充：基于领航车参考线筛选障碍物
  
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] GetPlatoonFollowScenariosByLeaderRefLine: ";
  }
  return GetPlatoonFollowScenariosByLeaderRefLine(frame, 1);
}

bool LaneFollowKeyScenarios::GetPlatoonFollowScenariosByLeaderRefLine(
    Frame* const frame, int mode) {
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] GetPlatoonFollowScenariosByLeaderRefLine: "
    << "ego_lane_id=" << frame->ego_lane_id();
  }

  auto platoon_leader_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
  if (platoon_leader_ref_line == nullptr) {
    return false;
  }

  const auto& leader_ref_line = platoon_leader_ref_line->reference_line();
  const std::string& leader_lane_id = leader_ref_line.id();

  // 获取自车在领航车参考线上的 s 坐标
  auto ego_s_iter = ego_s_on_lanes_.find(leader_lane_id);

  double ego_s = ego_s_iter->second;

  // 获取领航车在领航车参考线上的 s 坐标
  double leader_s = ego_s + 200.0;  // 默认前方 200m
  if (LeadVehicle::Instance()->is_valided()) {
    pnc::SLPoint leader_sl;
    pnc::Vec2d leader_xy(LeadVehicle::Instance()->current_path_point().x(),
                         LeadVehicle::Instance()->current_path_point().y());
    if (leader_ref_line.XYToSL(leader_xy, &leader_sl)) {
      leader_s = leader_sl.s();
    }
  }

  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] GetPlatoonFollowScenarios: leader_lane_id="
    << leader_lane_id << " ego_s=" << ego_s << " leader_s=" << leader_s;
  }

  // 筛选范围：s 方向 [ego_s - 30, leader_s]，l 方向 [-4, 4]
  const double s_min = ego_s - 30.0;
  const double s_max = leader_s;
  const double l_min = -4.0;
  const double l_max = 4.0;

  EudmScenario* scenario_ptr = nullptr;
  EudmScenario local_scenario;
  if (mode == 2) {
    if (key_scenarios_.empty()) {
      AERROR << "[EUDM/KeyScenarios] GetPlatoonFollowScenariosByLeaderRefLine: "
             << "mode=2 but key_scenarios_ is empty.";
      return false;
    }
    scenario_ptr = &key_scenarios_.back();
  } else {
    int id = static_cast<int>(key_scenarios_.size());
    local_scenario.set_id(id);
    local_scenario.set_ego_policy_label(EudmLatAction::PLATOON_FOLLOWING);
    local_scenario.set_probability(1.0);
    scenario_ptr = &local_scenario;
  }
  EudmScenario& scenario = *scenario_ptr;

  auto already_exists = [&scenario](const std::string& id) -> bool {
    for (int i = 0; i < scenario.key_obstacles_size(); ++i) {
      if (scenario.key_obstacles(i).id() == id) return true;
    }
    return false;
  };

  for (const auto& obs_pair : filtered_obstcles_) {
    const Obstacle* obstacle = obs_pair.second;

    const auto& obs_pos = obstacle->perception_obstacle().position();
    pnc::Vec2d obs_xy(obs_pos.x(), obs_pos.y());
    pnc::SLPoint obs_sl;
    if (!leader_ref_line.XYToSL(obs_xy, &obs_sl)) {
      continue;
    }

    // 领航车必须加入 scenario，不走 s/l 范围筛选
    if (LeadVehicle::Instance()->is_valided() &&
        obstacle->id() == LeadVehicle::Instance()->obstacle_ptr()->id()) {
      if (!already_exists(obstacle->id())) {
        scenario.add_key_obstacles()->CopyFrom(ConstructKeyObstacle(frame, obstacle));
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/KeyScenarios] GetPlatoonFollowScenarios add leader: "
          << obstacle->id() << " s=" << obs_sl.s() << " l=" << obs_sl.l();
        }
      }
      continue;
    }

    // van(ST_TRAILER 挂车头)车宽更大，横向筛选边界放宽到 ±4.5m
    const bool is_van =
        obstacle->perception_obstacle().sub_type() == pnc::PerceptionObstacle::ST_TRAILER;
    const double obs_l_min = is_van ? -4.5 : l_min;
    const double obs_l_max = is_van ? 4.5 : l_max;

    // Check if current position is within s/l range
    bool in_range = (obs_sl.s() >= s_min && obs_sl.s() <= s_max &&
                     obs_sl.l() >= obs_l_min && obs_sl.l() <= obs_l_max);

    // Check if prediction trajectory intersects with leader's ref line ahead of ego
    bool pred_intersects = false;
    if (!in_range && !already_exists(obstacle->id())) {
      const auto& traj = obstacle->trajectory();
      for (const auto& tp : traj.trajectory_point()) {
        if (tp.relative_time() <= 0.0) continue;
        pnc::Vec2d tp_xy(tp.path_point().x(), tp.path_point().y());
        pnc::SLPoint tp_sl;
        if (!leader_ref_line.XYToSL(tp_xy, &tp_sl)) continue;
        if (tp_sl.s() >= ego_s && tp_sl.s() <= leader_s &&
            tp_sl.l() >= l_min && tp_sl.l() <= l_max) {
          pred_intersects = true;
          break;
        }
      }
    }

    // Also check with box-based FrontDistanceAlongHeading: if the obstacle's
    // box is in front of the ego within s_front_, treat it as if in_range.
    bool box_near_front = false;
    if (!in_range && !already_exists(obstacle->id()) && !pred_intersects) {
      pnc::PathPoint ego_pp;
      ego_pp.set_x(pnc::TruckStateProvider::tractor_x());
      ego_pp.set_y(pnc::TruckStateProvider::tractor_y());
      ego_pp.set_theta(pnc::TruckStateProvider::tractor_heading());
      pnc::Box2d ego_box = pnc::TruckStateProvider::is_trailer_jointed()
          ? pnc::TruckHelper::TractorTrailerBox(ego_pp)
          : pnc::TruckHelper::TractorBox(ego_pp);
      pnc::Box2d obs_box(
          obstacle->perception_obstacle().position().x(),
          obstacle->perception_obstacle().position().y(),
          obstacle->perception_obstacle().heading(),
          obstacle->perception_obstacle().length(),
          obstacle->perception_obstacle().width());
      double front_dist = FrontDistanceAlongHeading(ego_box, obs_box);
      if (front_dist <= std::min(s_front_, leader_s) && IsObstacleInFront(ego_box, obs_box, 0.0)) {
        box_near_front = true;
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/KeyScenarios] GetPlatoonFollowScenarios box_near_front: "
          << obstacle->id() << " front_dist=" << front_dist;
        }
      }
    }

    if (in_range || pred_intersects || box_near_front) {
      if (!already_exists(obstacle->id())) {
        scenario.add_key_obstacles()->CopyFrom(ConstructKeyObstacle(frame, obstacle));
        if (pred_intersects) {
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/KeyScenarios] GetPlatoonFollowScenarios add obstacle by pred: "
            << obstacle->id() << " cur_s=" << obs_sl.s() << " cur_l=" << obs_sl.l();
          }
        } else {
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/KeyScenarios] GetPlatoonFollowScenarios add obstacle: "
            << obstacle->id() << " s=" << obs_sl.s() << " l=" << obs_sl.l();
          }
        }
      }
    }
  }

  double desired_speed = FLAGS_default_cruise_speed;
  auto iter = desired_speed_.find(leader_lane_id);
  if (iter != desired_speed_.end()) {
    desired_speed = iter->second;
  }
  scenario.set_desired_speed(desired_speed);

  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] PlatoonFollow mode=" << mode
    << ": " << scenario.key_obstacles_size() << " obstacles";
  }
  if (mode != 2) {
    key_scenarios_.push_back(std::move(local_scenario));
    key_scenarios_.back().set_ego_policy_label(EudmLatAction::PLATOON_FOLLOWING);
  }
  return true;
}

bool LaneFollowKeyScenarios::GetLaneChangeLeftScenarios(
    Frame* const frame) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/KeyScenarios] GetLaneChangeLeftScenarios: ";
      }
  std::unordered_set<std::string> interested_lane_ids_;
  if (!frame->ego_lane_id().empty()) {
    interested_lane_ids_.insert(frame->ego_lane_id());
  }
  if (frame->GetLeftReferenceLineInfo()) {
    interested_lane_ids_.insert(
        frame->GetLeftReferenceLineInfo()->reference_line().id());
  }
  // if (frame->GetRightReferenceLineInfo()) {
  //   interested_lane_ids_.insert(
  //       frame->GetRightReferenceLineInfo()->reference_line().id());
  // }

  EudmScenario scenario;
  int id = static_cast<int>(key_scenarios_.size());
  scenario.set_id(id);
  scenario.set_ego_policy_label(EudmLatAction::LANE_CHANGE_LEFT);
  scenario.set_probability(1.0);
  for (const auto& obs_pair : filtered_obstcles_) {
        if (IsOnAttentionLanes(obs_pair.second, obs_pair.second->project_infos(),
                           interested_lane_ids_, frame) ||
        (LeadVehicle::Instance()->is_valided() &&
         obs_pair.second->id() == LeadVehicle::Instance()->obstacle_ptr()->id()) ||
        IsAttentionONLeftLeftLane(frame, obs_pair.second) ||
        IsAttentionONNoLane(frame, obs_pair.second) ||
        IsAttentionONRightLane(frame, obs_pair.second)) {
      scenario.add_key_obstacles()->CopyFrom(ConstructKeyObstacle(frame, obs_pair.second));
    }
  }

  double desired_speed = FLAGS_default_cruise_speed;
  if (frame->GetLeftReferenceLineInfo()) {
    auto iter = desired_speed_.find(
        frame->GetLeftReferenceLineInfo()->reference_line().id());
    if (iter != desired_speed_.end()) {
      desired_speed = iter->second;
    }
  }
  scenario.set_desired_speed(desired_speed);

  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] LaneChangeLeft: " << scenario.key_obstacles_size() << " obstacles";
  }
  key_scenarios_.push_back(std::move(scenario));
  return true;
}

bool LaneFollowKeyScenarios::GetLaneChangeRightScenarios(
    Frame* const frame) {
   if (FLAGS_enable_eudm_debug_print) {
     AINFO << "[EUDM/KeyScenarios] GetLaneChangeRightScenarios: ";   
   }
  std::unordered_set<std::string> interested_lane_ids_;
  if (!frame->ego_lane_id().empty()) {
    interested_lane_ids_.insert(frame->ego_lane_id());
  }
  if (frame->GetRightReferenceLineInfo()) {
    interested_lane_ids_.insert(
        frame->GetRightReferenceLineInfo()->reference_line().id());
  }
  // if (!frame->GetRightReferenceLineInfo()) {
  //   interested_lane_ids_.insert(
  //       frame->GetRightReferenceLineInfo()->reference_line().id());
  // }

  EudmScenario scenario;
  int id = static_cast<int>(key_scenarios_.size());
  scenario.set_id(id);
  scenario.set_ego_policy_label(EudmLatAction::LANE_CHANGE_RIGHT);
  scenario.set_probability(1.0);
  for (const auto& obs_pair : filtered_obstcles_) {
    if (IsOnAttentionLanes(obs_pair.second, obs_pair.second->project_infos(),
                           interested_lane_ids_, frame) ||
        (LeadVehicle::Instance()->is_valided() &&
         obs_pair.second->id() == LeadVehicle::Instance()->obstacle_ptr()->id()) ||
        IsAttentionONRightRightLane(frame, obs_pair.second) ||
        IsAttentionONNoLane(frame, obs_pair.second) || 
        IsAttentionONLeftLane(frame, obs_pair.second)) {
      scenario.add_key_obstacles()->CopyFrom(ConstructKeyObstacle(frame, obs_pair.second));
    }
  }

  double desired_speed = FLAGS_default_cruise_speed;
  if (frame->GetRightReferenceLineInfo()) {
    auto iter = desired_speed_.find(
        frame->GetRightReferenceLineInfo()->reference_line().id());
    if (iter != desired_speed_.end()) {
      desired_speed = iter->second;
    }
  }
  scenario.set_desired_speed(desired_speed);

  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] LaneChangeRight: " << scenario.key_obstacles_size() << " obstacles";
  }
  key_scenarios_.push_back(std::move(scenario));
  return true;
}

bool LaneFollowKeyScenarios::IsAttentionONLeftLeftLane(
    Frame* const frame,
    const Obstacle* const obstacle) {
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] IsAttentionONLeftLeftLane_end ";   
  }
  if (!frame->GetLeftLeftReferenceLineInfo()) {
    return false;
  }

  if (IsObstacleOnLane(
          frame->GetLeftLeftReferenceLineInfo()->reference_line().id(),
          obstacle->project_infos())) {
    return false;
  }

  if (frame->GetLeftLeftReferenceLineInfo()->reference_line().id() != 
      obstacle->nearest_project_info().lane_id) {
    return false;
  }

  if (obstacle->maneuver_type() != ManeuverType::RIGHT_CHANGE) {
    return false;
  }

  return true;
}

bool LaneFollowKeyScenarios::IsAttentionONRightLane(
    Frame* const frame,
    const Obstacle* const obstacle) {
               if (FLAGS_enable_eudm_debug_print) {
                 AINFO << "[EUDM/KeyScenarios] IsAttentionONRightLane_end ";   
               }
  if (!frame->GetRightReferenceLineInfo()) {
    return false;
  }

  if (IsObstacleOnLane(
          frame->GetRightReferenceLineInfo()->reference_line().id(),
          obstacle->project_infos())) {
    return false;
  }

  if (frame->GetRightReferenceLineInfo()->reference_line().id() != 
      obstacle->nearest_project_info().lane_id) {
    return false;
  }

  if (obstacle->maneuver_type() != ManeuverType::LEFT_CHANGE) {
    return false;
  }
  return true;
}

bool LaneFollowKeyScenarios::IsAttentionONLeftLane(
    Frame* const frame,
    const Obstacle* const obstacle) {
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] IsAttentionONLeftLane_end ";   
  }
  if (!frame->GetLeftReferenceLineInfo()) {
    return false;
  }

  if (obstacle->maneuver_type() != ManeuverType::RIGHT_CHANGE) {
    return false;
  }

  if (IsObstacleOnLane(
          frame->GetLeftReferenceLineInfo()->reference_line().id(),
          obstacle->project_infos())) {
    return false;
  }

  if (frame->GetLeftReferenceLineInfo()->reference_line().id() != 
      obstacle->nearest_project_info().lane_id) {
    return false;
  }

  return true;
}

bool LaneFollowKeyScenarios::IsAttentionONRightRightLane(
    Frame* const frame,
    const Obstacle* const obstacle) {
                     if (FLAGS_enable_eudm_debug_print) {
                       AINFO << "[EUDM/KeyScenarios] IsAttentionONRightRightLane_end ";   
                     }
  if (!frame->GetRightRightReferenceLineInfo()) {
    return false;
  }

  if (IsObstacleOnLane(
          frame->GetRightRightReferenceLineInfo()->reference_line().id(),
          obstacle->project_infos())) {
    return false;
  }

  if (frame->GetRightRightReferenceLineInfo()->reference_line().id() != 
      obstacle->nearest_project_info().lane_id) {
    return false;
  }

  if (obstacle->maneuver_type() != ManeuverType::LEFT_CHANGE) {
    return false;
  }

  return true;
}

bool LaneFollowKeyScenarios::IsAttentionONNoLane(
    Frame* const frame,
    const Obstacle* const obstacle) {
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] IsAttentionONNoLane_end ";   
  }
  if (!obstacle->project_infos().empty()) {
    return false;
  }

  if (frame->ego_lane_id().empty()) {
    return false;
  }

  if (frame->ego_lane_id() != obstacle->nearest_project_info().lane_id) {
    return false;
  }

  return true;
}

double LaneFollowKeyScenarios::EstimateKeyObstacleAcc(
    const Obstacle* obstacle, const double measure_time) {
  // Perceived speed is noisy frame to frame; per-frame differencing drops many
  // samples at the gate and lags by seconds. Instead fit a least-squares line
  // to the speeds within kAccWindow by measurement time; the slope is the
  // acceleration.
  const std::string& obs_id = obstacle->id();
  const double obs_v = obstacle->speed();
  const double obs_a = obstacle->acceleration();

  auto& est = obstacle_acc_estimators_[obs_id];
  auto& samples = est.samples;
  auto& outliers = est.outliers;
  const double last_time =
      outliers.empty() ? (samples.empty() ? 0.0 : samples.back().first)
                       : outliers.back()[0];
  // Restart if time goes backwards or the gap exceeds the window; the same
  // prediction message is not added twice.
  if (!samples.empty() && (measure_time < last_time ||
                           measure_time - samples.back().first > kAccWindow)) {
    samples.clear();
  }
  double residual = 0.0;
  if (samples.empty()) {
    est.has_acc = false;
    outliers.clear();
    samples.emplace_back(measure_time, obs_v);
  } else if (measure_time > last_time) {
    // Glitches (a spike that decays back over a few frames, a zigzag) would
    // drag the slope to +-4. Judge each speed by its distance to the fitted
    // line, not by the step from the previous frame, so the whole glitch is
    // left out. A sustained offset is a real level change: shift older
    // samples onto it, slope unchanged.
    residual = obs_v - ExpectedSpeed(est, measure_time);
    if (std::fabs(residual) <= kAccOutlierSpeed) {
      outliers.clear();
      samples.emplace_back(measure_time, obs_v);
    } else {
      if (!outliers.empty() && (outliers.back()[2] > 0.0) != (residual > 0.0)) {
        outliers.clear();
      }
      outliers.push_back({measure_time, obs_v, residual});
      if (static_cast<int>(outliers.size()) >= kAccOutlierConfirm) {
        double offset = 0.0;
        for (const auto& outlier : outliers) {
          offset += outlier[2];
        }
        offset /= static_cast<double>(outliers.size());
        for (auto& sample : samples) {
          sample.second += offset;
        }
        for (const auto& outlier : outliers) {
          samples.emplace_back(outlier[0], outlier[1]);
        }
        outliers.clear();
      }
    }
  }
  while (measure_time - samples.front().first > kAccWindow) {
    samples.pop_front();
  }

  // Constant speed until the fit is ready
  double estimated_a = est.has_acc ? est.last_acc : 0.0;
  const double span = samples.back().first - samples.front().first;
  const bool ready = samples.size() >= 3 && span >= kAccMinSpan;
  if (ready) {
    estimated_a = pnc::Clamp(FitSlope(samples),
                             FLAGS_longitudinal_acceleration_lower_bound,
                             FLAGS_longitudinal_acceleration_upper_bound);
    est.last_acc = estimated_a;
    est.has_acc = true;
  }
  // A stationary vehicle's speed jitters around 0; don't let it start moving
  // in the simulation.
  if (obs_v < kAccStaticSpeed && estimated_a > 0.0) {
    estimated_a = 0.0;
  }
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] EstimateKeyObstacleAcc: obs=" << obs_id
          << " n=" << samples.size() << " span=" << span
          << " residual=" << residual << " outliers=" << outliers.size()
          << " ready=" << ready << " a=" << estimated_a << " obs_a=" << obs_a;
  }

  estimated_a = pnc::Clamp(
      estimated_a, FLAGS_longitudinal_acceleration_lower_bound,
      FLAGS_longitudinal_acceleration_upper_bound);
  return estimated_a;
}

double LaneFollowKeyScenarios::FitSlope(
    const std::deque<std::pair<double, double>>& samples, double* mean_t,
    double* mean_v) {
  double sum_t = 0.0;
  double sum_v = 0.0;
  for (const auto& sample : samples) {
    sum_t += sample.first;
    sum_v += sample.second;
  }
  const double avg_t = sum_t / static_cast<double>(samples.size());
  const double avg_v = sum_v / static_cast<double>(samples.size());
  double num = 0.0;
  double den = 0.0;
  for (const auto& sample : samples) {
    const double dt = sample.first - avg_t;
    num += dt * (sample.second - avg_v);
    den += dt * dt;
  }
  if (mean_t != nullptr) {
    *mean_t = avg_t;
  }
  if (mean_v != nullptr) {
    *mean_v = avg_v;
  }
  return den > 1e-6 ? num / den : 0.0;
}

double LaneFollowKeyScenarios::ExpectedSpeed(const ObstacleAccEstimator& est,
                                             const double t) {
  const auto& samples = est.samples;
  if (samples.size() >= 3 &&
      samples.back().first - samples.front().first >= kAccMinSpan) {
    double mean_t = 0.0;
    double mean_v = 0.0;
    const double slope = FitSlope(samples, &mean_t, &mean_v);
    return mean_v + slope * (t - mean_t);
  }
  return samples.back().second +
         (est.has_acc ? est.last_acc : 0.0) * (t - samples.back().first);
}

KeyObstacle 
LaneFollowKeyScenarios::ConstructKeyObstacle(
    Frame* const frame,
    const Obstacle* const obstacle) {
  KeyObstacle key_obstacle;
  key_obstacle.set_id(obstacle->id());
  key_obstacle.set_probability(1.0);
  key_obstacle.mutable_obstacle()->CopyFrom(obstacle->perception_obstacle());
  const auto& trajectory = obstacle->trajectory();
  for (const auto& tp : trajectory.trajectory_point()) {
    auto* ct = key_obstacle.add_trajectory();
    ct->mutable_path_point()->CopyFrom(tp.path_point());
    ct->set_v(tp.v());
    ct->set_a(tp.a());
    ct->set_relative_time(tp.relative_time());
    ct->set_delta(0.0);
  }

  // Apply the pre-computed estimated acceleration for filtered obstacles (the
  // estimation itself is done once per frame at the end of FilterObstacles);
  // other obstacles (e.g. the virtual leader) keep the raw perceived value.
  auto est_iter = estimated_obstacle_acc_.find(obstacle->id());
  if (est_iter != estimated_obstacle_acc_.end()) {
    const double est_a = est_iter->second;
    {
      const double heading = obstacle->perception_obstacle().heading();
      key_obstacle.mutable_obstacle()->mutable_acceleration()->set_x(
          est_a * std::cos(heading));
      key_obstacle.mutable_obstacle()->mutable_acceleration()->set_y(
          est_a * std::sin(heading));
    }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/KeyScenarios] key_obstacle id=" << obstacle->id()
      << " estimated_a=" << est_a;
    }
  }
  if (obstacle->maneuver_type() == ManeuverType::UNKNOWN) {
    key_obstacle.set_intention(KeyObstacle::UNKNOWN);
  } else if (obstacle->maneuver_type() == ManeuverType::STATIONARY) {
    key_obstacle.set_intention(KeyObstacle::STATIONARY);
  } else if (obstacle->maneuver_type() == ManeuverType::MOVING) {
    key_obstacle.set_intention(KeyObstacle::MOVING);
  } else if (obstacle->maneuver_type() == ManeuverType::LEFT_CHANGE) {
    key_obstacle.set_intention(KeyObstacle::LANE_CHANGE_LEFT);
  } else if (obstacle->maneuver_type() == ManeuverType::RIGHT_CHANGE) {
    key_obstacle.set_intention(KeyObstacle::LANE_CHANGE_RIGHT);
  } else if (obstacle->maneuver_type() == ManeuverType::STRAIGHT) {
    key_obstacle.set_intention(KeyObstacle::LANE_KEEPING);
  }

  key_obstacle.set_target_lane_id(ObstacleTargetLaneID(frame, obstacle));
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] key_obstacle id=" << obstacle->id()
    << " target_lane_id=" << key_obstacle.target_lane_id();
  }

  return key_obstacle;
}

std::string 
LaneFollowKeyScenarios::ObstacleTargetLaneID(
    Frame* const frame,
    const Obstacle* const obstacle) {
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] ObstacleTargetLaneID: obstacle=" << obstacle->id();
  }

  std::string platoon_lane_id;
  auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
  if (platoon_ref_line != nullptr) {
    platoon_lane_id = platoon_ref_line->reference_line().id();
  }
  
  // Lead vehicle from singleton has no project_infos, use its lane_id
  if (obstacle->project_infos().empty()) {
    if (LeadVehicle::Instance()->is_valided() &&
        obstacle->id() == LeadVehicle::Instance()->obstacle_ptr()->id() && !LeadVehicle::Instance()->lane_id().empty()) {
      std::string lv_lane_id;
      for (const auto& reference_line_info : frame->GetReferenceLineInfos()) {
        if (reference_line_info->reference_line().id() == LeadVehicle::Instance()->lane_id()) {
          lv_lane_id = reference_line_info->reference_line().id();
          break;
        }
      }
      if (lv_lane_id.empty()) {
        for (const auto& reference_line_info : frame->GetReferenceLineInfos()) {
          if (RoadTopologyHelper::Instance()->IsOverlap(reference_line_info->reference_line().id(), LeadVehicle::Instance()->lane_id())) {
            lv_lane_id = reference_line_info->reference_line().id();
          } 
        }
      }
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/KeyScenarios] ObstacleTargetLaneID: lead_vehicle found " << lv_lane_id << "lead_vehicle found " << LeadVehicle::Instance()->lane_id();
      }
      return lv_lane_id.empty() ? platoon_lane_id : lv_lane_id;
    }
    return platoon_lane_id;
  }
  
  // Find the nearest reference line (excluding the platoon leader reference
  // line, e.g. 9999) by minimum lateral distance.

  const auto& obs_pos = obstacle->perception_obstacle().position();
  const pnc::Vec2d obs_xy(obs_pos.x(), obs_pos.y());

  std::string nearest_lane_id;
  double min_l = std::numeric_limits<double>::infinity();
  // |l| of every candidate lane (|l| < 3.0 m), reused by the latch decision below.
  std::unordered_map<std::string, double> cand_l;
  for (const auto& ref_line_info : frame->GetReferenceLineInfos()) {
    if (ref_line_info->reference_line().id() == platoon_lane_id) continue;
    pnc::SLPoint sl;
    if (!ref_line_info->reference_line().XYToSL(obs_xy, &sl)) continue;
    constexpr double kLongiOffsetThres = 0.0;
    constexpr double kLongiTailExtendThres = 30.0;
    if (sl.s() < ref_line_info->reference_line().reference_points().front().s() -
                     kLongiOffsetThres ||
        sl.s() > ref_line_info->reference_line().reference_points().back().s() +
                     kLongiTailExtendThres) {
      continue;
    }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/KeyScenarios] ObstacleTargetLaneID ref_line="
            << ref_line_info->reference_line().id()
            << " sl.l=" << sl.l();
    }
    const double abs_l = std::fabs(sl.l());
    if (abs_l < 3.0) {
      cand_l[ref_line_info->reference_line().id()] = abs_l;
      if (abs_l < min_l) {
        min_l = abs_l;
        nearest_lane_id = ref_line_info->reference_line().id();
      }
    }
  }

  if (nearest_lane_id.empty()) { return platoon_lane_id; }
  return LatchTargetLane(obstacle->id(), nearest_lane_id, cand_l);
}

std::string LaneFollowKeyScenarios::LatchTargetLane(
    const std::string& obs_id,
    const std::string& argmin_lane_id,
    const std::unordered_map<std::string, double>& cand_l) {
  // 跨线车到两条参考线的距离只差几厘米，逐帧 argmin 会每帧翻。非对称阈值：进入新车道只需近
  // kLaneSwitchHysteresis，退回刚放弃的车道则要求 kLaneSwitchBackHysteresis 的优势，
  // 否则感知噪声就能把它翻回去。
  constexpr double kLaneSwitchHysteresis = 0.2;       // m
  constexpr double kLaneSwitchBackHysteresis = 0.4;  // m
  auto& latch = target_lane_latches_[obs_id];
  // 首次锁定，或 argmin 就是当前锁定车道（最常见）：直接采纳。
  // 锁定车道已不在候选集（车已离开它 3 m 以上）时也直接采纳：此时已不存在迟滞意义。
  if (latch.lane_id.empty() || argmin_lane_id == latch.lane_id ||
      cand_l.find(latch.lane_id) == cand_l.end()) {
    if (!latch.lane_id.empty() && argmin_lane_id != latch.lane_id) {
      latch.left_lane = latch.lane_id;
    }
    latch.lane_id = argmin_lane_id;
    return latch.lane_id;
  }
  const double advantage = cand_l.at(latch.lane_id) - cand_l.at(argmin_lane_id);
  const bool is_back = argmin_lane_id == latch.left_lane;
  const double need = is_back ? kLaneSwitchBackHysteresis : kLaneSwitchHysteresis;
  if (advantage < need) {
    return latch.lane_id;
  }
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/KeyScenarios] ObstacleTargetLaneID switch obs=" << obs_id
          << " " << latch.lane_id << " -> " << argmin_lane_id
          << " adv=" << advantage << " back=" << is_back;
  }
  latch.left_lane = latch.lane_id;
  latch.lane_id = argmin_lane_id;
  return latch.lane_id;
}

// 从 TruckModelOptimizerOSQP::SmoothKappa 迁移（优化器原函数仍保留）：窗口均值 + dkappa 限速 + 幅值限（0.03）。
bool LaneFollowKeyScenarios::SmoothKappaLocal(
    const std::vector<pnc::PathPoint>& path_points,
    std::vector<std::pair<double, double>>* const smooth_kappas) {
  if (smooth_kappas == nullptr || path_points.size() < 2) return false;
  const auto Signum = [](const double v) {
    if (v < pnc::kMathEpsilon) return -1;
    if (v > pnc::kMathEpsilon) return 1;
    return 0;
  };
  const int num = static_cast<int>(path_points.size());
  smooth_kappas->assign(num, std::make_pair(0.0, 0.0));
  constexpr int kWindow = 10;
  constexpr double kMaxDKappa = 0.01 / 10.0;
  constexpr double kMaxKappa = 0.03;
  for (int i = 0; i < num; ++i) {
    double sum = 0.0, size = 0.0;
    for (int j = std::max(0, i - kWindow); j < std::min(num, i + kWindow + 1); ++j) {
      sum += path_points[j].kappa(); ++size;
    }
    (*smooth_kappas)[i] = std::make_pair(path_points[i].s(), sum / size);
    if (i > 0) {
      const double ds = (*smooth_kappas)[i].first - (*smooth_kappas)[i - 1].first;
      const double dkappa = ((*smooth_kappas)[i].second - (*smooth_kappas)[i - 1].second) / ds;
      if (std::fabs(dkappa) > kMaxDKappa - pnc::kMathEpsilon) {
        (*smooth_kappas)[i].second = (*smooth_kappas)[i - 1].second + Signum(dkappa) * kMaxDKappa * ds;
      }
      if (std::fabs((*smooth_kappas)[i].second) > kMaxKappa - pnc::kMathEpsilon) {
        (*smooth_kappas)[i].second = Signum((*smooth_kappas)[i].second) * kMaxKappa;
      }
    }
  }
  return true;
}

void LaneFollowKeyScenarios::CalculateDesiredSpeed(Frame* const frame) {
  desired_speed_.clear();
  // 仅领航车历史参考线用平滑曲率做限速，防止历史轨迹尖峰曲率把 desired_speed 打崩。
  std::string leader_line_id;
  if (frame->GetPlatoonLeaderReferenceLineInfo() != nullptr) {
    leader_line_id = frame->GetPlatoonLeaderReferenceLineInfo()->reference_line().id();
  }
  for (const auto& reference_line_info : frame->GetReferenceLineInfos()) {
    // 0. target speed：自车低于巡航限速时取巡航限速（向上提速），已高于时取自车当前车速
    //（不再额外压速度）。
    const double ego_speed = pnc::TruckStateProvider::speed();
    const double target_speed = std::max(reference_line_info->cruise_speed(), ego_speed);
    // 1. speed limit by kappa
    const std::vector<pnc::PathPoint>& ref_points =
        reference_line_info->reference_line().reference_points();
    double ego_s = ego_s_on_lanes_[reference_line_info->reference_line().id()];
    std::vector<std::pair<double, double>> smooth_kappas;
    const bool use_smooth = !leader_line_id.empty() &&
        reference_line_info->reference_line().id() == leader_line_id &&
        SmoothKappaLocal(ref_points, &smooth_kappas);
    double max_kappa = pnc::kMathEpsilon;
    for (size_t pi = 0; pi < ref_points.size(); ++pi) {
      const auto& pt = ref_points[pi];
      if (pt.s() < ego_s) continue;
      max_kappa = std::max(max_kappa, std::fabs(use_smooth ? smooth_kappas[pi].second : pt.kappa()));
    }
    double min_radius = 1 / max_kappa;
    min_radius = std::max(min_radius, 10.0);

    const pnc::TruckConfig& truck_config =
        pnc::TruckConfigProvider::GetConfig();
    const auto& steer_info = frame->GetSteerInfo();
    double steer_ratio = truck_config.tractor_config().steer_ratio();
    double wheel_base = truck_config.tractor_config().wheel_base();
    double steer_angle = steer_info.steer_angle_actual() / steer_ratio;
    double steer_radius =
        wheel_base / (std::fabs(steer_angle) + pnc::kMathEpsilon);
    steer_radius = pnc::Clamp(steer_radius, 10.0, 1e5);

    double max_centric_acceleration_limit =
        CalMaxCentricAccelerationLimit(min_radius);
    double max_centric_acceleration_limit_by_steer_angle =
        CalMaxCentricAccelerationLimit(steer_radius);
    max_centric_acceleration_limit =
        std::fmin(max_centric_acceleration_limit,
                  max_centric_acceleration_limit_by_steer_angle);
    double speed_limit_by_kappa =
        std::sqrt(max_centric_acceleration_limit / max_kappa);

    // 2. speed limit by map
    // double speed_limit_by_map = target_speed;
    // if (FLAGS_enable_map_speed_limit) {
    //   for (double s = ego_s; s < ref_points.back().s(); s += 10.0) {
    //     if (s > ego_s + 80.0) {
    //       break;
    //     }
    //     double speed_limit_ref_line = target_speed;
    //     // reference_line_info->reference_line().GetSpeedLimitFromS(
    //     //     s, &speed_limit_ref_line);
    //     speed_limit_by_map = std::min(speed_limit_by_map, speed_limit_ref_line);
    //   }
    // }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/KeyScenarios] CalculateDesiredSpeed lane="
      << reference_line_info->reference_line().id()
      << " ego_speed=" << ego_speed
      << " target_speed=" << target_speed
      << " speed_limit_by_kappa=" << speed_limit_by_kappa
      << " max_centric_a=" << max_centric_acceleration_limit
      << " (by_radius=" << max_centric_acceleration_limit_by_steer_angle << ")"
      << " platoon_target=" << PlatoonInstruction::Instance()->command().target_speed();
    }
    // desired_speed_[reference_line_info->reference_line().id()] = std::min(
    //     std::min(target_speed, speed_limit_by_kappa),
    //     PlatoonInstruction::Instance()->command().target_speed());
    desired_speed_[reference_line_info->reference_line().id()] = 
        std::min(target_speed, speed_limit_by_kappa);
  }

}

double LaneFollowKeyScenarios::CalMaxCentricAccelerationLimit(const double min_radius) {
  double max_lat_acc = 1.5;
  if (min_radius >= 250.0) {
    max_lat_acc = max_lat_acc * 1.0;
  } else if (min_radius >= 50.0 && min_radius < 250.0) {
    max_lat_acc = max_lat_acc * (1.0 - ((250 - min_radius) / 100) * 0.1); 
  } else if (min_radius >= 10.0 && min_radius < 50.0) {
    max_lat_acc = max_lat_acc * (0.1 + 0.7 * (min_radius - 10) / (50 - 10)); 
  } else {
    max_lat_acc = max_lat_acc * 0.1;
  }
  max_lat_acc = pnc::Clamp(max_lat_acc, 0.2 * max_lat_acc, max_lat_acc);
  return max_lat_acc;
}

} // namespace planning
} // namespace deepway