/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/truck_state/truck_state_provider.h"
#include "common/util/truck_helper.h"
#include "common/planning_gflags/planning_gflags.h"
#include "platoon/lead_vehicle.h"
#include "tasks/deciders/eudm/safety_checker/safety_checker.h"
#include "tasks/deciders/eudm/forward_simulation/forward_simulation.h"

#include <cmath>
#include <limits>

namespace deepway {
namespace planning{

SafetyChecker::SafetyChecker(
    const SafetyCheckerConfig& config, Frame* const frame)
    : config_(config), frame_(frame) {}

void SafetyChecker::Check(bool* const is_safe) { 
  *is_safe = true; 
}

bool SafetyChecker::StrictSafetyCheck(const int start_index,
                                      const int end_index,
                                      EudmScenario* const scenario,
                                      const std::string& gap_rear_id,
                                      std::vector<std::string>* front_continue_skip_ids,
                                      std::vector<SafetyCollisionHit>* collision_hits,
                                      bool skip_last_half_second,
                                      const std::unordered_map<std::string, double>*
                                          pred_path_lengths) {
  const auto& ego_traj = scenario->ego_trajectory();
  if (ego_traj.empty()) {
    return false;
  }
  int i = 0;
  for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
    const auto& obst_traj = scenario->key_obstacles(i).trajectory();
    // 是否锥桶（障碍物级属性，与时间步无关，先算好供 j 循环判）。
    const bool obst_is_cone =
        scenario->key_obstacles(i).obstacle().sub_type() ==
            pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
        scenario->key_obstacles(i).obstacle().sub_type() ==
            pnc::PerceptionObstacle::ST_OTHER_CONE;
    if (FLAGS_enable_eudm_debug_print) {
      ADEBUG << "StrictSafetyCheck: obstacle[" << i << "] id="
      << scenario->key_obstacles(i).id()
      << " traj_size=" << obst_traj.size();
    }
    if (obst_traj.empty()) {
      continue;
    }
    // Use the intersection of valid index ranges for ego and obstacle
    int check_start = std::max(0, start_index);
    int check_end = std::min({end_index,
                              static_cast<int>(ego_traj.size()) - 1,
                              static_cast<int>(obst_traj.size()) - 1});
    if (check_start > check_end) {
      continue;  // No overlapping trajectory range
    }
    double pred_length = std::numeric_limits<double>::infinity();
    if (pred_path_lengths != nullptr) {
      const auto it = pred_path_lengths->find(scenario->key_obstacles(i).id());
      if (it != pred_path_lengths->end()) {
        pred_length = it->second;
      }
    }

    // 若障碍物与自车起点 TractorTrailerBox 碰撞但 TractorBox 无碰撞，
    // 说明障碍物在挂车包络范围内但实际不影响牵引车，跳过该障碍物。
    if (!obst_traj.empty()) {
      const auto& first_ego_pt = scenario->ego_trajectory(0);
      pnc::Box2d first_ego_tt_box =
          pnc::TruckHelper::TractorTrailerBox(first_ego_pt.path_point());
      pnc::Box2d first_ego_t_box =
          pnc::TruckHelper::TractorBox(first_ego_pt.path_point());
      const auto& first_obst_pt = obst_traj[0];
      pnc::Box2d first_obst_box(
          first_obst_pt.path_point().x(),
          first_obst_pt.path_point().y(),
          first_obst_pt.path_point().theta(),
          scenario->key_obstacles(i).obstacle().length(),
          scenario->key_obstacles(i).obstacle().width());
      if (first_ego_tt_box.IsOverlap(first_obst_box) &&
          !first_ego_t_box.IsOverlap(first_obst_box)) {
        if (FLAGS_enable_eudm_debug_print) {
          ADEBUG << "skip obstacle[" << i
          << "]: overlaps TractorTrailerBox but not TractorBox at start";
        }
        continue;
      }
    }
    
    // Pre-compute the maximum |delta| across the entire trajectory range
    // for the false-positive check (large steer angle at low speed).
    double max_delta_abs = 0.0;
    int num = 0;
    int trailor_crash_num = 0;
    bool continue_flag = false;
    bool front_continue_flag = false;
    // First trajectory index at which this obstacle actually overlaps the ego
    // (after all the false-positive filters), plus whether the ego is the one
    // running into the obstacle (obstacle ahead of ego).
    int first_overlap_index = -1;
    bool first_overlap_ego_hits_obs = false;
    for (int j = check_start; j <= check_end; ++j) {
      const CandidateTrajectoryPoint& ego_pt = ego_traj[j];
      const CandidateTrajectoryPoint& obst_pt = obst_traj[j];
      // 非领航车的锥桶（领航刚绕开的施工/占道桶）不参与碰撞检测。
      if (obst_is_cone && !obst_pt.is_lead()) {
        if (FLAGS_enable_eudm_debug_print && j == check_start) {
          ADEBUG << "skip obstacle[" << i << "] id="
                 << scenario->key_obstacles(i).id()
                 << ": cone without is_lead, no collision check";
        }
        continue;
      }
      max_delta_abs = std::max(max_delta_abs,
                               std::fabs(ego_traj[j].delta()));
      pnc::Box2d ego_box =
          pnc::TruckStateProvider::is_trailer_jointed()
              ? pnc::TruckHelper::TractorTrailerBox(ego_pt.path_point())
              : pnc::TruckHelper::TractorBox(ego_pt.path_point());    
      pnc::Box2d obst_box(obst_pt.path_point().x(), obst_pt.path_point().y(),
                          obst_pt.path_point().theta(),
                          scenario->key_obstacles(i).obstacle().length(),
                          scenario->key_obstacles(i).obstacle().width());
      if (ego_box.IsOverlap(obst_box)) {
        // Beyond the prediction the trajectory is only extrapolated, so an
        // overlap there is not a hard collision.
        if (obst_pt.path_point().s() > pred_length) {
          if (FLAGS_enable_eudm_debug_print) {
            ADEBUG << "skip obstacle[" << i << "] at index [" << j
                   << "]: beyond prediction (s=" << obst_pt.path_point().s()
                   << " > " << pred_length << ")";
          }
          continue;
        }
        // 驶离判定（目的：豁免侧方 FREIGHT_HAULER（卡车/半挂）转弯/驶离时
        // 车尾甩蹭自车侧/尾的既成擦碰）：obs 为 hauler 类型，且在自车左侧其
        // 航向比自车偏左超过 4°（或右侧且偏右超过 4°），即越行越背离自车航向，
        // 认为驶离。此时若交叠多边形的全部顶点同时位于自车牵引车后缘之后、
        // 且落在 obs 自身后半（其车尾半侧），视为车尾甩蹭，不计碰撞。
        const double obst_dx = obst_box.center_x() - ego_box.center_x();
        const double obst_dy = obst_box.center_y() - ego_box.center_y();
        // obs 相对自车体系的横向位置：正=左侧，负=右侧
        const double lat_obs =
            -obst_dx * ego_box.sin_heading() + obst_dy * ego_box.cos_heading();
        // 航向偏差：正=比自车偏左，负=偏右；需超过 4° 才算驶离
        const double heading_offset = pnc::NormalizeAngle(
            obst_pt.path_point().theta() - ego_pt.path_point().theta());
        constexpr double kMinDriveAwayHeadingOffset = 4.0 * M_PI / 180.0;
        if (scenario->key_obstacles(i).obstacle().sub_type() ==
                pnc::PerceptionObstacle::ST_FREIGHT_HAULER &&
            std::fabs(heading_offset) > kMinDriveAwayHeadingOffset &&
            lat_obs * heading_offset > 0.0) {
          // 相交多边形全部顶点都落在自车牵引车 box 后缘之后、且同时位于
          // obst 自身后半（其车尾半侧）时，视为 obs 尾部甩蹭自车挂车，
          // 不计碰撞。
          std::vector<pnc::Vec2d> overlap_poly;
          if (BoxOverlapPolygon(ego_box, obst_box, &overlap_poly)) {
            const pnc::Box2d tractor_box =
                pnc::TruckHelper::TractorBox(ego_pt.path_point());
            const double tractor_rear = -tractor_box.length() * 0.5;
            bool all_behind = true;
            for (const auto& pt : overlap_poly) {
              const double dt_x = pt.x() - tractor_box.center_x();
              const double dt_y = pt.y() - tractor_box.center_y();
              const double lon_tractor = dt_x * tractor_box.cos_heading() +
                                         dt_y * tractor_box.sin_heading();
              const double do_x = pt.x() - obst_box.center_x();
              const double do_y = pt.y() - obst_box.center_y();
              const double lon_obs =
                  do_x * obst_box.cos_heading() + do_y * obst_box.sin_heading();
              if (lon_tractor >= tractor_rear || lon_obs >= 0.0) {
                all_behind = false;
                break;
              }
            }
            if (all_behind) {
              if (FLAGS_enable_eudm_debug_print) {
                ADEBUG << "skip obstacle[" << i << "] at index [" << j
                       << "]: overlap polygon behind tractor rear and in "
                          "obstacle rear half (heading_offset="
                       << heading_offset * 180.0 / M_PI
                       << "deg lat_obs=" << lat_obs << ")";
              }
              continue;
            }
          }
        }
        // 标志位置位时，忽略最后 0.5s 的碰撞检测
        if (skip_last_half_second) {
          if (j > 27) {
            if (FLAGS_enable_eudm_debug_print) {
              ADEBUG << "skip obstacle[" << i << "] at index [" << j
                     << "]: within last 3 points (check_end=" << check_end << ")";
            }
            continue;
          }
        }
        // If this obstacle was previously skipped due to front_continue_flag,
        // skip the overlap check entirely for all subsequent time steps.
        if (front_continue_skip_ids != nullptr) {
          const std::string& obs_id = scenario->key_obstacles(i).id();
          bool was_skipped = false;
          for (const auto& skip_id : *front_continue_skip_ids) {
            if (skip_id == obs_id) {
              was_skipped = true;
              break;
            }
          }
          if (was_skipped) continue;
        }
        if (FLAGS_enable_eudm_debug_print) {
          ADEBUG << "StrictSafetyCheck IsOverlap obst_box length="
          << obst_box.length() << " width=" << obst_box.width();
        }
        if (ego_pt.v() <= 0.1) continue;
        // If at all previous trajectory points the ego was in front of
        // this obstacle (ego is the obstacle's leading vehicle), skip
        // the collision as it is not a real collision.
        {
          bool ego_always_in_front = true;
          for (int k = 1; k < j; ++k) {
            const auto& prev_ego_pt = ego_traj[k];
            const auto& prev_obst_pt = obst_traj[k];
            pnc::Box2d prev_ego_box =
                pnc::TruckStateProvider::is_trailer_jointed()
                    ? pnc::TruckHelper::TractorTrailerBox(
                          prev_ego_pt.path_point())
                    : pnc::TruckHelper::TractorBox(
                          prev_ego_pt.path_point());
            pnc::Box2d prev_obst_box(
                prev_obst_pt.path_point().x(),
                prev_obst_pt.path_point().y(),
                prev_obst_pt.path_point().theta(),
                scenario->key_obstacles(i).obstacle().length(),
                scenario->key_obstacles(i).obstacle().width());
            pnc::Box2d prev_ego_tractor_box =
                pnc::TruckHelper::TractorBox(prev_ego_pt.path_point());
            pnc::TurnSignal lc_dir = LeadVehicle::Instance()->lane_change_direction();
            // 双向投影互测：若 obs 也在 ego 车头前方（互相都在对方前方 => 对向/迎面而来而非跟随），
            // "ego 永远是它的前车"前提不成立，豁免作废，按真实碰撞判定。
            if (!IsObstacleAhead(prev_obst_box, prev_ego_tractor_box) ||
                IsObstacleAhead(prev_ego_tractor_box, prev_obst_box) ||
                scenario->key_obstacles(i).id() == gap_rear_id) {
              if (FLAGS_enable_eudm_debug_print) {
                ADEBUG << "IsObstacleAhead";
              }
              ego_always_in_front = false;
              break;             
            } 
            if (lc_dir != pnc::TurnSignal::TURN_NONE) {
              // 打灯通常意味着自车可能横向压进 obs 前方，in-front 判定作废。
              // 例外：自车向右（左）打灯、航向比 obs 向右（左）偏 3° 以上，且
              // 牵引车头四个角点投到 obs 车体系后横向全部落在右（左）侧 ——
              // 说明自车正在向右（左）让开 obs 前方，维持 ego_always_in_front。
              const bool turn_right = lc_dir == pnc::TurnSignal::TURN_RIGHT;
              bool turn_away = false;
              if (turn_right || lc_dir == pnc::TurnSignal::TURN_LEFT) {
                const double kMinHeadingDiff = 3.0 * M_PI / 180.0;
                // 航向逆时针为正；NormalizeAngle 后为负即自车偏右、为正即偏左。
                const double heading_diff = pnc::NormalizeAngle(
                    prev_ego_pt.path_point().theta() -
                    prev_obst_pt.path_point().theta());
                if (turn_right ? heading_diff < -kMinHeadingDiff
                               : heading_diff > kMinHeadingDiff) {
                  std::vector<pnc::Vec2d> ego_tractor_corners;
                  prev_ego_tractor_box.GetAllCorners(&ego_tractor_corners);
                  bool all_corners_on_side = true;
                  for (const auto& corner : ego_tractor_corners) {
                    const double dx = corner.x() - prev_obst_box.center_x();
                    const double dy = corner.y() - prev_obst_box.center_y();
                    // obs 车体系横向坐标，左正右负。
                    const double lateral =
                        -prev_obst_box.sin_heading() * dx +
                        prev_obst_box.cos_heading() * dy;
                    if (turn_right ? lateral >= 0.0 : lateral <= 0.0) {
                      all_corners_on_side = false;
                      break;
                    }
                  }
                  turn_away = all_corners_on_side;
                }
              }
              if (turn_away) {
                if (FLAGS_enable_eudm_debug_print) {
                  ADEBUG << "lc TURN_" << (turn_right ? "RIGHT" : "LEFT")
                         << " and tractor fully on obst "
                         << (turn_right ? "right" : "left") << ", keep "
                         << "ego_always_in_front";
                }
                continue;
              }
              if (FLAGS_enable_eudm_debug_print) {
                ADEBUG << "lc_dir != TURN_NONE";
              }
              ego_always_in_front = false;
              break;
            }
            // if (!IsObstacleInFront(prev_obst_box, prev_ego_box, 0.1) && (lc_dir != pnc::TurnSignal::TURN_NONE)) {
            //   ADEBUG << "IsObstacleInFront";
            //   ego_always_in_front = false;
            //   break;
            // }
          }
          if (ego_always_in_front) {
            if (FLAGS_enable_eudm_debug_print) {
              ADEBUG << "skip obstacle[" << i << "] at index [" << j
              << "]: ego always in front of obstacle";
            }
            continue_flag = true;
            trailor_crash_num ++;
            if (trailor_crash_num >= 2 || obst_pt.v() - ego_pt.v() > 4.0) {
              front_continue_flag = true;
            } 
            continue;
          }
        }
        // 大转角(>0.22 rad)或领航车与自车航向角差>40°时，低速场景下
        // TractorTrailerBox 包络可能与实际挂车位置差异大，导致误判碰撞。
        // 若用 TractorBox 无重叠，则认为是误判，不计入碰撞计数。
        const double kHeadingDiffThresh = 40.0 * M_PI / 180.0;
        double heading_diff = 0.0;
        if (LeadVehicle::Instance()->is_valided()) {
          heading_diff = std::fabs(pnc::NormalizeAngle(
              LeadVehicle::Instance()->current_path_point().theta() -
              scenario->ego_trajectory(0).path_point().theta()));
        }
        const bool false_positive_conditions =
            ((max_delta_abs > 0.22 || heading_diff > kHeadingDiffThresh) &&
            ego_pt.v() < 4.5 )|| ego_pt.v() < 1.5 || continue_flag;
        if (pnc::TruckStateProvider::is_trailer_jointed() &&
            false_positive_conditions) {
          pnc::Box2d tractor_box =
              pnc::TruckHelper::TractorBox(ego_pt.path_point());
          if (!tractor_box.IsOverlap(obst_box) || front_continue_flag) {
            if (front_continue_flag && front_continue_skip_ids != nullptr) {
              front_continue_skip_ids->push_back(
                  scenario->key_obstacles(i).id());
            }
            if (FLAGS_enable_eudm_debug_print) {
              ADEBUG << "false positive: obstacle[" << i << "] at index ["
              << j << "] (max_delta=" << max_delta_abs
              << " heading_diff=" << heading_diff * 180.0 / M_PI
              << "deg)";
            }
            continue_flag = true;
            continue;
          } else {
            continue_flag = false;
          }
        }

        if (check_start == 11) {
          pnc::Box2d obst_box_min(obst_pt.path_point().x(),
                                  obst_pt.path_point().y(),
                                  obst_pt.path_point().theta(),
                                  scenario->key_obstacles(i).obstacle().length(),
                                  scenario->key_obstacles(i).obstacle().width() -0.1);
          if (!ego_box.IsOverlap(obst_box_min)) {
            if (FLAGS_enable_eudm_debug_print) {
              ADEBUG << "IsOverlap release 0.08";
            }
            continue;
          }
        } else if (check_start == 21) {
          pnc::Box2d obst_box_min(obst_pt.path_point().x(),
                                  obst_pt.path_point().y(),
                                  obst_pt.path_point().theta(),
                                  scenario->key_obstacles(i).obstacle().length() - 0.05,
                                  scenario->key_obstacles(i).obstacle().width() - 0.2);
          if (!ego_box.IsOverlap(obst_box_min)) {
            if (FLAGS_enable_eudm_debug_print) {
              ADEBUG << "IsOverlap release 0.15";
            }
            continue;
          }
        }
        if (FLAGS_enable_eudm_debug_print) {
          ADEBUG << "ego collides with obstacle[" << i << "] at index [" << j
          << "]";
        }
        if (first_overlap_index < 0) {
          first_overlap_index = j;
          // Obstacle ahead of the ego along the ego heading => the ego runs
          // into the obstacle (ego rear-ends / front-hits the social vehicle).
          // first_overlap_ego_hits_obs = IsObstacleAhead(ego_box, obst_box);
          first_overlap_ego_hits_obs = true;
        }
        num++;
        if (num >= 2) {
          if (collision_hits != nullptr) {
            SafetyCollisionHit hit;
            hit.obst_index = i;
            hit.first_overlap_index = first_overlap_index;
            hit.ego_hits_obs = first_overlap_ego_hits_obs;
            collision_hits->push_back(hit);
          }
          return false;
        }
      }
    }
  }
  return true;
}

} // namespace planning
} // namespace deepway