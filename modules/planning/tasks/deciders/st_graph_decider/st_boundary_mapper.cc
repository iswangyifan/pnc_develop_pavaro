/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/st_graph_decider/st_boundary_mapper.h"

#include <vector>
#include <string>

#include "pnc_point.pb.h"
#include "common/math/math_utils.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/math/path_matcher.h"
#include "pnc_map/reference_line.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/truck_state/truck_state_provider.h"
#include "platoon/lead_vehicle.h"
#include "platoon/platoon_instruction.h"

namespace {
constexpr double kDoubleEpsilon = 1.0e-6;
constexpr double kMinSampleDistance = 3.0;
} //namespace

namespace deepway {
namespace planning {

StBoundaryMapper::StBoundaryMapper(
    const StGraphDeciderConfig& st_graph_decider_config,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info, 
    Frame* const frame,
    const std::shared_ptr<PlanningInternal>& internal)
    : st_graph_config_(st_graph_decider_config),
      reference_line_info_(reference_line_info), 
      frame_(frame),
      internal_(internal) {
  path_data_ = reference_line_info_->path_data();
  truck_config_ = pnc::TruckConfigProvider::GetConfig();
  st_boundarys_.clear();
}

bool StBoundaryMapper::MapObstaclesToSTBoundaries() {
  if (path_data_.TotalLength() < kDoubleEpsilon) {
    AERROR << "The length of planned path is too short.";
    return false;
  }
  if (path_data_.planned_path().size() < 2) {
    AERROR << "Number of path points is too few.";
    return false;
  }
  st_boundarys_.clear();
  // ADEBUG << path_data_.DebugString();
  // clear obstacle st_boundary
  PathDecision* path_decision = reference_line_info_->path_decision();
  path_decision->EraseStBoundaries();
  
  ADEBUG << "path data total length: " << path_data_.TotalLength();
  double min_stop_obs_s = std::numeric_limits<double>::max();
  std::string nearest_stop_obs_id;
  std::vector<std::string> stop_obstacle_ids;

  if (LeadVehicle::Instance()->is_valided()) {
    auto* obstacle_ptr = LeadVehicle::Instance()->obstacle_ptr().get();
    if (obstacle_ptr == nullptr) {
      AWARN << "obstacle ptr is nullptr.";
    } else {
      ComputeLVSTBoundary(obstacle_ptr);
    }

    const ObjectDecisionType& leader_decision =
        obstacle_ptr->longitudinal_decision();
    if (leader_decision.has_stop()) {
      // find closest stop decision obstacle
      stop_obstacle_ids.push_back(obstacle_ptr->id());
      const auto& stop_point = leader_decision.stop().stop_point();
      const auto& match_point = pnc::PathMatcher::MatchToPath(
          path_data_.planned_path(), stop_point.x(), stop_point.y());
      ADEBUG << "stop_point x: " << stop_point.x()
             << ", stop_point y: " << stop_point.y()
             << ", match_point s: " << match_point.s()
             << ", path init_point x: "
             << path_data_.reference_points().front().x()
             << ", path init_point y: "
             << path_data_.reference_points().front().y() << ", obs_x: "
             << LeadVehicle::Instance()
                    ->obstacle_ptr()
                    ->perception_obstacle()
                    .position()
                    .x()
             << ", obs_y: "
             << LeadVehicle::Instance()
                    ->obstacle_ptr()
                    ->perception_obstacle()
                    .position()
                    .y();
      // double stop_s = std::fmin(match_point.s(), path_data_.TotalLength());
      double stop_s = match_point.s();

      if (stop_s < min_stop_obs_s && stop_s >= 0.0) {
        min_stop_obs_s = stop_s;
        nearest_stop_obs_id = obstacle_ptr->id();
      }
    }
  }

  for (const auto* obstacle_item_ptr : path_decision->obstacles().Items()) {
    Obstacle* obstacle_ptr = path_decision->Find(obstacle_item_ptr->id());
    if (obstacle_ptr == nullptr) {
      AWARN << "obstacle ptr is nullptr.";
      continue;
    }
    ADEBUG << "obstacle id: " << obstacle_ptr->id()
           << " , x: " << obstacle_ptr->perception_obstacle().position().x()
           << " , y: " << obstacle_ptr->perception_obstacle().position().y()
           << " , v: " << obstacle_ptr->speed()
           << " , a: " << obstacle_ptr->acceleration()
           << " , prediction trajectory size is: "
           << obstacle_ptr->trajectory().trajectory_point_size();

    if (FLAGS_enable_occ_in_speed_planning) {
      if (obstacle_ptr->is_occ() &&
          pnc::TruckStateProvider::speed() >=
              FLAGS_speed_using_occ_in_speed_planning) {
        continue;
      }
    } else {
      if (obstacle_ptr->is_occ()) {
        continue;
      }
    }

    // oncoming obst
    if (obstacle_ptr->speed() *
            cos(obstacle_ptr->perception_obstacle().heading()) <
        -1.0) {
      if (obstacle_ptr->perception_obstacle().type() ==
              pnc::PerceptionObstacle::VEHICLE &&
          obstacle_ptr->perception_obstacle().position().x() >=
              FLAGS_longitudinal_range_oncoming_vehicle) {
        ADEBUG << "obstacle is oncoming vehicle, x: "
               << obstacle_ptr->perception_obstacle().position().x();
        continue;
      } else if (obstacle_ptr->perception_obstacle().type() ==
                     pnc::PerceptionObstacle::BICYCLE &&
                 obstacle_ptr->perception_obstacle().position().x() >=
                     (FLAGS_longitudinal_range_oncoming_vehicle / 3)) {
        ADEBUG << "obstacle is oncoming bicycle, x: "
               << obstacle_ptr->perception_obstacle().position().x();
        continue;
      }
    }

    // if (st_graph_config_.ignore_back_obstacle() &&
    //     IgnoreBackObstacleInCurrentLane(obstacle_ptr)) {
    //   continue;
    // }

    if (IgnoreFrontObstaclesInOppositeLane(obstacle_ptr)) {
      ADEBUG << "On opposite lane, Ignore front obstacle";
      continue;
    }

    if (!obstacle_ptr->HasLongitudinalDecision()) {
      ComputeSTBoundary(obstacle_ptr);
      continue;
    }
    const ObjectDecisionType& decision = obstacle_ptr->longitudinal_decision();
    if (decision.has_stop()) {
      // find closest stop decision obstacle
      stop_obstacle_ids.push_back(obstacle_ptr->id());
      const auto& stop_point = decision.stop().stop_point();
      const auto& match_point = pnc::PathMatcher::MatchToPath(
            path_data_.planned_path(), stop_point.x(), stop_point.y());
      ADEBUG << "stop_point x: " << stop_point.x() 
             << ", stop_point y: " << stop_point.y() 
             << ", match_point s: " << match_point.s()
             << ", path init_point x: " << path_data_.reference_points().front().x()
             << ", path init_point y: " << path_data_.reference_points().front().y()
             << ", obs_x: " << obstacle_ptr->perception_obstacle().position().x()
             << ", obs_y: " <<  obstacle_ptr->perception_obstacle().position().y();
      // double stop_s = std::fmin(match_point.s(), path_data_.TotalLength());
      double stop_s = match_point.s();
      
      if (stop_s < min_stop_obs_s) {
        min_stop_obs_s = stop_s;
        nearest_stop_obs_id = obstacle_ptr->id();
      }  
    } else if (decision.has_follow() || decision.has_overtake() ||
               decision.has_yield()) {
        ComputeSTBoundaryWithDecision(decision, obstacle_ptr);
    } else if (decision.has_ignore()) {
      ADEBUG << "obstacle longitudinal_decision is ingore " ;
    } else {
      ADEBUG << "obstacle no mapping for decision " ;
    }
  }
  // generate closest stop obstacle's st_boundary
  if (!stop_obstacle_ids.empty()) {
    for (const auto& obs_id : stop_obstacle_ids) {
      if (!nearest_stop_obs_id.empty() && obs_id == nearest_stop_obs_id) {
        Obstacle* stop_obs_ptr = nullptr;
        if (LeadVehicle::Instance()->is_valided() &&
            LeadVehicle::Instance()->obstacle_ptr() &&
            nearest_stop_obs_id ==
                LeadVehicle::Instance()->obstacle_ptr()->id()) {
          stop_obs_ptr = LeadVehicle::Instance()->obstacle_ptr().get();
        } else {
          stop_obs_ptr = path_decision->Find(obs_id);
        }
        if (stop_obs_ptr) {
          ADEBUG << "min stop obstacle s: " << min_stop_obs_s;
          GenerateStopStBoundary(min_stop_obs_s, stop_obs_ptr);
        }
      }
    }
  }

  for (const auto& st_boundary : st_boundarys_) {
    ADEBUG << "id: " << st_boundary->DebugString();
  }

  if (!st_boundarys_.empty()) {
    PostProcess();
  }

  return true;
}

void StBoundaryMapper::ComputeSTBoundary(Obstacle* const obstacle_ptr) {
  std::vector<STPoint> upper_st_points;
  std::vector<STPoint> lower_st_points;
  if (!GetOverlapBoundaryPoints(path_data_.planned_path(), *obstacle_ptr,
                                &upper_st_points, &lower_st_points)) {
    AINFO << "Failed get overlap boundary points";
    return;
  }

  STBoundary st_boundary = STBoundary::CreateInstance(
      lower_st_points, upper_st_points);
  // ADEBUG << "st_boundary is empty: " << st_boundary.IsEmpty();
  st_boundary.set_id(obstacle_ptr->id());
  st_boundary.set_longitudinal_distance_buffer(FLAGS_longitudinal_safe_distance);
  obstacle_ptr->set_st_boundary(st_boundary);
  st_boundarys_.emplace_back(std::make_shared<STBoundary>(st_boundary));
  return;
}

void StBoundaryMapper::ComputeSTBoundaryWithDecision(
    const ObjectDecisionType& decision, 
    Obstacle* const obstacle) const {
  if (obstacle == nullptr) {
    return;
  }
  if (decision.has_follow()) {}
  ADEBUG << "ComputeSTBoundaryWithDecision";
  return; 
}

void StBoundaryMapper::GenerateStopStBoundary(
    double lower_s, Obstacle* const obstacle_ptr) {
  std::vector<STPoint> upper_st_points;
  std::vector<STPoint> lower_st_points;
  lower_s = lower_s - truck_config_.tractor_config().wheel_base() -
            truck_config_.tractor_config().front_overhang_length();
 
  lower_s = std::fmax(0.0, lower_s);

  double upper_s = lower_s + obstacle_ptr->bounding_box().length();
  // upper_s = std::fmax(upper_s, path_data_.TotalLength());

  lower_st_points.emplace_back(lower_s, 0.0);
  lower_st_points.emplace_back(lower_s, FLAGS_trajectory_time_length);
  upper_st_points.emplace_back(upper_s, 0.0);
  upper_st_points.emplace_back(upper_s, FLAGS_trajectory_time_length);

  STBoundary st_boundary = STBoundary::CreateInstance(
      lower_st_points, upper_st_points);
  st_boundary.set_id(obstacle_ptr->id());
  st_boundary.set_boundary_type(STBoundary::BoundaryType::STOP);
  const ObjectDecisionType& decision = obstacle_ptr->longitudinal_decision();
  bool is_accurate_stop = decision.stop().obstacle_stop_type() == ObstacleStopType::DESTINATION ? true : false;
  st_boundary.set_accurate_stop(is_accurate_stop);
  double stop_dist_buffer = 0.0;
  if (is_accurate_stop) {
    stop_dist_buffer = 0.0;
  } else if (obstacle_ptr->is_virtual()) {
    stop_dist_buffer = 5.0;
  } else {
    if (LeadVehicle::Instance()->is_valided() &&
        LeadVehicle::Instance()->obstacle_ptr() &&
        obstacle_ptr->id() == LeadVehicle::Instance()->obstacle_ptr()->id()) {
      stop_dist_buffer = PlatoonInstruction::Instance()->command()
                             .min_safe_following_distance();
    } else {
      stop_dist_buffer = FLAGS_longitudinal_safe_distance;
    }
  }
  st_boundary.set_longitudinal_distance_buffer(stop_dist_buffer);
  
  if (LeadVehicle::Instance()->is_valided() &&
      LeadVehicle::Instance()->obstacle_ptr() &&
      obstacle_ptr->id() == LeadVehicle::Instance()->obstacle_ptr()->id()) {
    st_boundary.set_is_leading_vehicle(true);
  }

  obstacle_ptr->set_st_boundary(st_boundary);
  
  ADEBUG << "Generate Stop StBoundary" << ", id: " << obstacle_ptr->id();
}

bool StBoundaryMapper::GetOverlapBoundaryPoints(
    const std::vector<pnc::PathPoint>& planned_path, const Obstacle& obstacle,
    std::vector<STPoint>* const upper_st_points,
    std::vector<STPoint>* const lower_st_points) {
  double init_s = planned_path.front().s();
  double end_s = planned_path.back().s();
  double distance = 0.0;
  //preprocess
  double init_s_frenet_point = path_data_.frenet_points().front().s();
  // ADEBUG << "path data init s in frenet points is: " <<
  // init_s_frenet_point;
  // double end_s_frenet_point = path_data_.frenet_points().back().s();
  // ADEBUG << "path data end s in frenet points is: " << end_s_frenet_point;
  auto obs_position = obstacle.perception_obstacle().position();

  pnc::SLPoint obs_sl_point;
  reference_line_info_->reference_line().XYToSL(
      {obs_position.x(), obs_position.y()}, &obs_sl_point);
  
  // if (!HasKmergeOrRightTurnLane() || std::fabs(obs_sl_point.l()) < 1.5) {
  //   if (obs_sl_point.s() < init_s_frenet_point ||
  //       obs_sl_point.s() > end_s_frenet_point) {
  //     ADEBUG << "obstacle trajectory point is out of range";
  //     return (lower_st_points->size() > 1 && upper_st_points->size() > 1);
  //   }
  // }
  // if (IgnoreBackObstacleInCurrentLane(&obstacle) ||
  //     obs_sl_point.s() > end_s_frenet_point) {
  //   ADEBUG << "obstacle trajectory point is out of range";
  //   return (lower_st_points->size() > 1 && upper_st_points->size() > 1);
  // }

  if (IgnoreBackObstacles(&obstacle)) {
    ADEBUG << "Ignore back obstacle";
    return (lower_st_points->size() > 1 && upper_st_points->size() > 1);
  }

  double truck_x = pnc::TruckStateProvider::tractor_x();
  double truck_y = pnc::TruckStateProvider::tractor_y();
  double truck_heading = pnc::TruckStateProvider::tractor_heading();
  double front_edge_to_center = truck_config_.trailer_config().front_edge_to_center();

  pnc::Vec2d truck_xy(truck_x + front_edge_to_center * std::cos(truck_heading), 
                      truck_y + front_edge_to_center * std::sin(truck_heading));
  pnc::SLPoint truck_sl;
  reference_line_info_->reference_line().XYToSL(truck_xy, &truck_sl);
  ADEBUG << "obs_sl_point.s(), init_s_frenet_point: " 
         << obs_sl_point.s() << ", " 
         << init_s_frenet_point;

  if (!obstacle.HasTrajectory() && obstacle.is_static() &&
      !obstacle.is_lead_vehicle() && !obstacle.is_occ()) {
    ADEBUG << "obs: " << obstacle.id() << " does not has trajectory";
    if (obs_sl_point.s() < init_s_frenet_point ) {
      ADEBUG << "obstacle trajectory point is out of range";
      return (lower_st_points->size() > 1 && upper_st_points->size() > 1);
    }
    const pnc::Box2d& obs_box = obstacle.bounding_box();
    for (double pt_s = init_s; pt_s <= end_s; pt_s += distance) {
      pnc::PathPoint path_point;
      if (!path_data_.GetPathPointByS(pt_s, &path_point)) {
        return false;
      }
      distance = CalculateBoxDistance(path_point, obs_box);
      ADEBUG << "The distance between path_point_s: " << pt_s
             << " and obs id: " << obstacle.id() << " is: " << distance;
      if (distance <= kDoubleEpsilon) {
        double lower_s = pt_s;
        lower_s = std::fmax(0.0, lower_s);
        double upper_s = pt_s + obs_box.length();
        // upper_s = std::fmin(upper_s, path_data_.TotalLength());

        lower_st_points->emplace_back(lower_s, 0.0);
        lower_st_points->emplace_back(lower_s, FLAGS_trajectory_time_length);
        upper_st_points->emplace_back(upper_s, 0.0);
        upper_st_points->emplace_back(upper_s, FLAGS_trajectory_time_length);
        break;
      }
      distance = std::fmax(distance, kMinSampleDistance);
    }
  } else if (obs_sl_point.s() < init_s_frenet_point) {
    // 障碍物在车后方的场景
    pnc::Trajectory obs_trajectory = obstacle.trajectory();
    for (int i = 0; i < obs_trajectory.trajectory_point_size(); ++i) {
      const auto& obs_trajectory_point = obs_trajectory.trajectory_point(i);
      double traj_point_time = obs_trajectory_point.relative_time();
      if (traj_point_time < -1.0) {
        continue;
      }
      double obs_traj_x = obs_trajectory_point.path_point().x();
      double obs_traj_y = obs_trajectory_point.path_point().y();
      auto match_point = pnc::PathMatcher::MatchToPath(
          path_data_.planned_path(), obs_traj_x, obs_traj_y);
      const pnc::Box2d& obs_box = obstacle.GetBoundingBox(obs_trajectory_point);

      pnc::SLPoint obs_traj_sl_point;
      reference_line_info_->reference_line().XYToSL(
          {obs_traj_x, obs_traj_y}, &obs_traj_sl_point);
      static constexpr double kObstacleLateralValue = 1.5;
      if (fabs(obs_traj_sl_point.l()) >= kObstacleLateralValue) {
        continue;
      }

      if (obs_traj_sl_point.s() - truck_sl.s() < init_s ||
          obs_traj_sl_point.s() - truck_sl.s() > path_data_.TotalLength()) {
        continue;
      }

      static constexpr double kObstacleLengthBuffer = 2.0;
      double lower_s = obs_traj_sl_point.s() - truck_sl.s() - 
          obs_box.length() / 2 - kObstacleLengthBuffer;
      double upper_s = obs_traj_sl_point.s() - truck_sl.s() + 
          obs_box.length() / 2 + kObstacleLengthBuffer;

      lower_st_points->emplace_back(lower_s, traj_point_time);
      upper_st_points->emplace_back(upper_s, traj_point_time);
    }
  } else {
    pnc::Trajectory obs_trajectory;
    if (!obstacle.is_occ()) {
      obs_trajectory = obstacle.trajectory();
    } else {
      double x0 = obstacle.perception_obstacle().position().x();
      double y0 = obstacle.perception_obstacle().position().y();
      // double theta = obstacle.perception_obstacle().heading();
      double theta = 0.0;
      double v0 = obstacle.speed();
      double a = obstacle.acceleration();
      ADEBUG << "is_lead_vehicle=" << obstacle.is_lead_vehicle() << ", x=" << x0
            << ", y=" << y0 << ", theta=" << theta * 57.3 << ", v=" << v0
            << ", a=" << a;

      const double kDeltaT = 0.1;
      double time_length = obstacle.is_lead_vehicle() ? 8.0 : 3.0;
      int n_steps = static_cast<int>(time_length / kDeltaT); 
      for (int i = 1.0; i < n_steps; ++i) {
        double t = i * kDeltaT;
        double v = v0 + a * t;
        double s = v0 * t + 0.5 * a * t * t;
        double x = x0 + s * std::cos(theta);
        double y = y0 + s * std::sin(theta);
        pnc::TrajectoryPoint point;
        point.mutable_path_point()->set_x(x);
        point.mutable_path_point()->set_y(y);
        point.mutable_path_point()->set_theta(theta);
        point.set_v(v);
        point.set_a(a);
        point.set_relative_time(t);
        auto tem_pt = obs_trajectory.add_trajectory_point();
        *tem_pt = point;
        ADEBUG << ", x=" << x << ", y=" << y << ", theta=" << theta * 57.3
               << ", v=" << v;
      }
    }
    for (int i = 0; i < obs_trajectory.trajectory_point_size(); ++i) {
      const auto& obs_trajectory_point = obs_trajectory.trajectory_point(i);
      double traj_point_time = obs_trajectory_point.relative_time();
      // ADEBUG << "traj_point_time: " << traj_point_time;
      if (obstacle.perception_obstacle().type() ==
              pnc::PerceptionObstacle::BICYCLE &&
          obstacle.speed() * cos(obstacle.perception_obstacle().heading()) <
              -1.0 &&
          traj_point_time > 4.0) {
        break;
      }
      if (traj_point_time < -1.0) {
        continue;
      }
      double obs_traj_x = obs_trajectory_point.path_point().x();
      double obs_traj_y = obs_trajectory_point.path_point().y();
      auto match_point = pnc::PathMatcher::MatchToPath(
          path_data_.planned_path(), obs_traj_x, obs_traj_y);
      // pnc::TrajectoryPoint lead_vehicle_traj_point;
      // bool is_lead_vehicle = false;

      // if (obstacle.id() == "1") {
      //   ADEBUG << "yyz_id=1";
      //   pnc::SLPoint obs_traj_sl_point;
      //   reference_line_info_->reference_line().XYToSL(
      //     {obs_traj_x, obs_traj_y}, &obs_traj_sl_point);
      //   obs_traj_sl_point.set_l(0.0);
      //   pnc::Vec2d xy;
      //   reference_line_info_->reference_line().SLToXY(obs_traj_sl_point, &xy);

      //   lead_vehicle_traj_point.mutable_path_point()->set_x(xy.x());
      //   lead_vehicle_traj_point.mutable_path_point()->set_y(xy.y());

      //   // obs_box_info = obstacle.GetBoundingBox(lead_vehicle_traj_point);
      // } else {
      //   // obs_box_info = obstacle.GetBoundingBox(obs_trajectory_point);
      // }
      
      // const pnc::Box2d& obs_box = obs_box_info;
      const pnc::Box2d& obs_box = obstacle.GetBoundingBox(obs_trajectory_point);
      ADEBUG << "obs_point(x, y, theta): " << obs_traj_x << ", " << obs_traj_y
             << ", " << obs_trajectory_point.path_point().theta() * 57.3;
      // ADEBUG << "match_point: " << match_point.x() << ", " << match_point.y();
      // ADEBUG << "obs_box: " << obs_box.DebugString();
      if (obstacle.is_occ() &&
          !obstacle.original_occ_polygon().outer().empty()) {
        pnc::Polygon2d occ_polygon = GetOccPolygon(obstacle, obs_trajectory_point);
        if (!CheckOccOverlap(match_point, occ_polygon)) {
          ADEBUG << "obstacle trajectory point is out of range";
          continue;
        }
      } else if (!CheckOverlap(match_point, obs_box)) {
        ADEBUG << "obstacle trajectory point is out of range";
        continue;
      }

      if (obstacle.speed() * cos(obstacle.perception_obstacle().heading()) <
          -1.0) {
        double angle_diff =
            pnc::AngleDiff(obstacle.perception_obstacle().heading(),
                           frame_->planning_start_point().path_point().theta());
        // ADEBUG << "id: " << obstacle.id() << ", angle_diff: " << angle_diff;

        if (angle_diff < M_PI * 0.9) {
          auto obstacle_cur_ref_line =
              reference_line_info_->path_decision()->Find(obstacle.id());
          if (obstacle_cur_ref_line &&
              reference_line_info_->reference_line().IsOnLane(
                  obstacle_cur_ref_line->sl_boundary())) {
            if (traj_point_time > 4.0) {
              break;
            }
          }
        }

        double ego_speed = frame_->planning_start_point().v();
        double ego_time = std::numeric_limits<double>::infinity();
        if (ego_speed > pnc::TruckConfigProvider::GetConfig()
                            .tractor_config()
                            .max_abs_speed_when_stopped()) {
          ego_time = (match_point.s() -
                      frame_->planning_start_point().path_point().s()) /
                     ego_speed;
        }
        // ADEBUG << "id: " << obstacle.id() << ", ego_time: " << ego_time
        //                       << ", traj_point_time: " << traj_point_time;
        // const double time_buffer = 6.0;
        // if (ego_time > traj_point_time + time_buffer) {
        //   continue;
        // }
      }

      pnc::SLPoint obs_traj_sl_point;
      reference_line_info_->reference_line().XYToSL({obs_traj_x, obs_traj_y},
                                                    &obs_traj_sl_point);
      ADEBUG << "obs_traj_s = " << obs_traj_sl_point.s() << " ; obs_traj_l = " << obs_traj_sl_point.l();
      // static constexpr double kObstacleLateralValue = 1.5;
      // if ((obstacle.maneuver_type() == ManeuverType::LEFT_CHANGE || 
      //      obstacle.maneuver_type() == ManeuverType::RIGHT_CHANGE) && 
      //     fabs(obs_traj_sl_point.l()) >= kObstacleLateralValue) {
      //   continue;
      // }

      for (double pt_s = init_s; pt_s <= end_s; pt_s += distance) {
        pnc::PathPoint path_point;
        if (!path_data_.GetPathPointByS(pt_s, &path_point)) {
          return false;
        }
        distance = CalculateBoxDistance(path_point, obs_box);
        // ADEBUG << "The distance between path_point_s: " << pt_s
        //        << " and obs id: " << obstacle.id()
        //        << " 's trajectory point: " << i << " is: " << distance;
        if (distance <= kDoubleEpsilon) {
          // ADEBUG << "collision point s:" << pt_s;
          bool find_low = false;
          bool find_up = false;
          double backward_distance = -kMinSampleDistance;
          double forward_distance = truck_config_.tractor_config().length() + 
                                    obs_box.length();
          if (frame_->truck_state().trailer_jointed()) {
            forward_distance += truck_config_.trailer_config().length();
          }
          double fine_tuning_step_length = 0.1;
          double lower_s = std::fmax(0.0, pt_s + backward_distance);
          double upper_s = pt_s + forward_distance;

          while (lower_s < upper_s) {
            if (find_low && find_up) {
              break;
            }
            if (!find_low) {
              pnc::PathPoint path_point;
              if (!path_data_.GetPathPointByS(lower_s, &path_point)) {
                return false;
              }
              if (!CheckOverlap(path_point, obs_box)) {
                lower_s += fine_tuning_step_length;
              } else {
                find_low = true;
                // ADEBUG << "lower path_point: "
                //        << " traj_point_time: " << traj_point_time
                //        << " x: " << path_point.x() << "  y: " << path_point.y()
                //        << "  z: " << path_point.z()
                //        << "  theta: " << path_point.theta()
                //        << "  k: " << path_point.kappa()
                //        << "  dk: " << path_point.dkappa()
                //        << "  ddk: " << path_point.ddkappa()
                //        << "  s: " << path_point.s()
                //        << "  theta_sub: " << path_point.theta_sub() << "\n";
              }
            }
            if (!find_up) {
              pnc::PathPoint path_point;
              if (!path_data_.GetPathPointByS(upper_s, &path_point)) {
                return false;
              }
              if (!CheckOverlap(path_point, obs_box)) {
                upper_s -= fine_tuning_step_length;
              } else {
                find_up = true;
                // ADEBUG << "upper path_point: "
                //        << " traj_point_time: " << traj_point_time
                //        << " x: " << path_point.x() << "  y: " << path_point.y()
                //        << "  z: " << path_point.z()
                //        << "  theta: " << path_point.theta()
                //        << "  k: " << path_point.kappa()
                //        << "  dk: " << path_point.dkappa()
                //        << "  ddk: " << path_point.ddkappa()
                //        << "  s: " << path_point.s()
                //        << "  theta_sub: " << path_point.theta_sub() << "\n";
              }
            }
          }
          // lower_s = std::fmin(path_data_.TotalLength(), lower_s);
          upper_s = std::fmin(path_data_.TotalLength(), upper_s);
          upper_s = std::fmax(upper_s, lower_s);
          if (find_low && find_up) {
            lower_st_points->emplace_back(lower_s, traj_point_time);
            upper_st_points->emplace_back(upper_s, traj_point_time);
            // ADEBUG << "traj_point_time: " << traj_point_time  << ", and upper_s, lower_s: " << upper_s << ", " << lower_s;
          }
          break;
        }
        distance = std::fmax(distance, kMinSampleDistance);
      }
    }
  }
  return (lower_st_points->size() > 1 && upper_st_points->size() > 1);
}

double StBoundaryMapper::CalculateBoxDistance(
    const pnc::PathPoint& path_point, const pnc::Box2d& obs_box) {
  double l_buffer = st_graph_config_.boundary_buffer_l();
  const pnc::Box2d& tractor_box = GenerateTractorBox(path_point, l_buffer);
  double distance = pnc::Box2d::AccurateDistance(tractor_box, obs_box);

  if (frame_->truck_state().trailer_jointed()) {
    const pnc::Box2d& trailer_box = GenerateTrailerBox(path_point, l_buffer);
    double dis_trailer = pnc::Box2d::AccurateDistance(trailer_box, obs_box);
    distance = std::fmin(distance, dis_trailer);
  }

  return distance;
}

bool StBoundaryMapper::CheckOverlap(const pnc::PathPoint& path_point, 
                                    const pnc::Box2d& obs_box) {
  double l_buffer = st_graph_config_.boundary_buffer_l();

  const pnc::Box2d& tractor_box = GenerateTractorBox(path_point, l_buffer);
  bool is_overlap = obs_box.IsOverlap(tractor_box);
  // if (is_overlap) {
  //   ADEBUG << "tractor_box is overlap";
  //   ADEBUG << "obs_box: " << obs_box.DebugString();
  //   ADEBUG << "tractor_box: " << tractor_box.DebugString();
  // }
  // if (frame_->truck_state().trailer_jointed()) {
  //   const pnc::Box2d& trailer_box = GenerateTrailerBox(path_point, l_buffer);
  //   is_overlap = (is_overlap || obs_box.IsOverlap(trailer_box));
  //   if (is_overlap) {
  //     ADEBUG << "trailer_box is overlap";
  //     ADEBUG << "trailer_box: " << trailer_box.DebugString();
  //   }
  // }
  return  is_overlap;
}

pnc::Polygon2d StBoundaryMapper::GetOccPolygon(
    const Obstacle& obstacle,
    const pnc::TrajectoryPoint& traj_point) const {
  const auto& original_polygon = obstacle.original_occ_polygon();
  const auto& perception_obstacle = obstacle.perception_obstacle();

  // Compute the transform from original perception position to trajectory point position
  double origin_x = perception_obstacle.position().x();
  double origin_y = perception_obstacle.position().y();
  double origin_theta = perception_obstacle.heading();

  double traj_x = traj_point.path_point().x();
  double traj_y = traj_point.path_point().y();
  double traj_theta = traj_point.path_point().theta();

  double d_theta = traj_theta - origin_theta;
  double cos_d_theta = std::cos(d_theta);
  double sin_d_theta = std::sin(d_theta);

  // Transform each point of the original polygon:
  // 1. Translate to origin-relative coordinates
  // 2. Rotate by heading difference
  // 3. Translate to trajectory point position
  std::vector<pnc::Vec2d> transformed_points;
  for (const auto& pt : original_polygon.outer()) {
    double rel_x = pt.x() - origin_x;
    double rel_y = pt.y() - origin_y;
    double new_x = rel_x * cos_d_theta - rel_y * sin_d_theta + traj_x;
    double new_y = rel_x * sin_d_theta + rel_y * cos_d_theta + traj_y;
    transformed_points.emplace_back(new_x, new_y);
  }

  return pnc::Polygon2d(transformed_points);
}

bool StBoundaryMapper::CheckOccOverlap(
    const pnc::PathPoint& path_point,
    pnc::Polygon2d& occ_polygon) {
  double l_buffer = st_graph_config_.boundary_buffer_l();
  const pnc::Box2d& tractor_box = GenerateTractorBox(path_point, l_buffer);
  return occ_polygon.IsOverlap(tractor_box);
}

//calcuate tractor's box
pnc::Box2d StBoundaryMapper::GenerateTractorBox(
    const pnc::PathPoint& path_point, const double l_buffer) {
  double rear_axle_to_center = truck_config_.tractor_config().rear_axle_to_center();
  double center_x = path_point.x() + std::cos(path_point.theta()) * rear_axle_to_center;
  double center_y = path_point.y() + std::sin(path_point.theta()) * rear_axle_to_center;

  return pnc::Box2d(center_x, center_y, path_point.theta(), 
                    truck_config_.tractor_config().length(), 
                    truck_config_.tractor_config().width() + l_buffer);
}

// calcuate trailer's box
pnc::Box2d StBoundaryMapper::GenerateTrailerBox(
    const pnc::PathPoint& path_point, const double l_buffer) {
  double tractor_rear_axle_to_hitch = truck_config_.tractor_rear_axle_to_hitch();
  double hitch_x = path_point.x() - std::cos(path_point.theta()) * tractor_rear_axle_to_hitch;
  double hitch_y = path_point.y() - std::sin(path_point.theta()) * tractor_rear_axle_to_hitch;
  
  double front_axle_to_center = truck_config_.trailer_config().front_axle_to_center();
  double center_x = hitch_x - std::cos(path_point.theta_sub()) * front_axle_to_center;
  double center_y = hitch_y - std::sin(path_point.theta_sub()) * front_axle_to_center;

  return pnc::Box2d(center_x, center_y, path_point.theta_sub(),
                    truck_config_.trailer_config().length(), 
                    truck_config_.trailer_config().width() + l_buffer);
}

bool StBoundaryMapper::IgnoreBackObstacleInCurrentLane(
    const Obstacle* const obstacle_ptr) {
  const auto& lane_change_status = internal_->planning_status().lane_change_status();
  if (lane_change_status.status() != LaneChangeStatus::LANE_FOLLOW) {
    ADEBUG << "NOT IN LaneFollow, Not Ignore back obstacle in current lane!";
    return false;
  }

  if (!reference_line_info_->reference_line().IsOnLane(obstacle_ptr->sl_boundary())) {
    if (obstacle_ptr->sl_boundary().end_s() < -st_graph_config_.ignore_back_obstacle_distance()) {
      ADEBUG << "Far away from reference line. Ignore back obstacle in current lane!";
      return true;
    }
    ADEBUG << "NOT IN Current Lane, Not Ignore back obstacle in current lane!";
    return false;
  }
  
  double tractor_front2center = truck_config_.tractor_config().front_overhang_length() + 
      truck_config_.tractor_config().wheel_base();
  double truck_x = pnc::TruckStateProvider::tractor_x();
  double truck_y = pnc::TruckStateProvider::tractor_y();
  double truck_heading = pnc::TruckStateProvider::tractor_heading();

  pnc::Vec2d truck_xy(truck_x + tractor_front2center * std::cos(truck_heading),
                      truck_y + tractor_front2center * std::sin(truck_heading));
  pnc::SLPoint truck_sl;
  if (!reference_line_info_->reference_line().XYToSL(truck_xy, &truck_sl)) {
    return false;
  }
  double ego_end_s = std::fmax(truck_sl.s(), reference_line_info_->tractor_sl_boundary().end_s());

  double obs_start_s = obstacle_ptr->sl_boundary().start_s();
  if (ego_end_s > obs_start_s) {
    return true;
  }
  return false;
}

bool StBoundaryMapper::IgnoreFrontObstaclesInOppositeLane(
    const Obstacle* const obstacle_ptr) {
  auto cur_reference_line_info = frame_->GetCurrentReferenceLineInfo();
  if (!cur_reference_line_info) {
    return false;
  }
  if (cur_reference_line_info->reference_line().travel_direction() !=
      pnc::TravelDirection::IN_NEGATIVE_DIRECTION) {
    return false;
  }
  Obstacle* obstacle_in_cur_ref =
      cur_reference_line_info->path_decision()->Find(obstacle_ptr->id());
  if (!obstacle_in_cur_ref) {
    return false;
  }
  SLBoundary obs_sl_boundary_cur = obstacle_in_cur_ref->sl_boundary();

  double ego_end_s = cur_reference_line_info->tractor_sl_boundary().end_s();
  double obs_s =
      std::fmin(obs_sl_boundary_cur.end_s(), obs_sl_boundary_cur.start_s());
  if (cur_reference_line_info->reference_line().IsOnLane(obs_sl_boundary_cur,
                                                         0.3)) {
    if (obs_s > ego_end_s + 60.0) {
      ADEBUG << "On Opposite Lane, obs_s: " << obs_s
             << ", ego_end_s: " << ego_end_s;
      return true;
    }
  }
  return false;
}

bool StBoundaryMapper::IgnoreBackObstacles(const Obstacle* const obstacle_ptr) {
  const auto& lane_change_status =
      internal_->planning_status().lane_change_status();
  if (lane_change_status.status() != LaneChangeStatus::LANE_FOLLOW &&
      lane_change_status.status() != LaneChangeStatus::LANE_CHANGE_PREPARE) {
    ADEBUG << "Not in LaneFollow or LANE_CHANGE_PREPARE, can't ignore back obstacle in current lane!";
    return false;
  }
  double tractor_back2center =
      truck_config_.tractor_config().back_overhang_length();
  double truck_x = pnc::TruckStateProvider::tractor_x();
  double truck_y = pnc::TruckStateProvider::tractor_y();
  double truck_heading = pnc::TruckStateProvider::tractor_heading();

  pnc::Vec2d truck_xy(truck_x - tractor_back2center * std::cos(truck_heading), 
                      truck_y - tractor_back2center * std::sin(truck_heading));
  pnc::SLPoint truck_sl;
  if (!reference_line_info_->reference_line().XYToSL(truck_xy, &truck_sl)) {
    return true;
  }
  double ego_start_s = std::fmin(
      truck_sl.s(), reference_line_info_->tractor_sl_boundary().start_s());

  double obs_end_s = obstacle_ptr->sl_boundary().end_s();
  ADEBUG << "ego_start_s: " << ego_start_s << ", obs_end_s: " << obs_end_s;

  if (reference_line_info_->reference_line().IsOnLane(
                                        obstacle_ptr->sl_boundary(), 0.3)) {
    if (obs_end_s < ego_start_s) {
      ADEBUG << "obstacle behind ego in current lane, ignore";
      return true;
    } else {
      ADEBUG << "obstacle in front of ego in current lane, NOT ignore";
      return false;
    }
  } else {
    // obstacle in right turn lane
    if (reference_line_info_->reference_line().lane_type() ==
            pnc::LaneType::LAT_RIGHT_TURN_LANE &&
        ego_start_s - st_graph_config_.ignore_back_obstacle_distance() <
            obs_end_s) {
      ADEBUG << "NOT ignore obstacle behind ego in right turn lane";
      return false;
    }

    // obstacle in merged lane
    auto left_reference_line_info = frame_->GetLeftReferenceLineInfo();
    auto right_reference_line_info = frame_->GetRightReferenceLineInfo();
    std::string ego_lane_id = reference_line_info_->path_id();
    if (left_reference_line_info != nullptr) {
      std::string left_lane_id = left_reference_line_info->path_id();
      if (RoadTopologyHelper::Instance()->OverlapType(
              ego_lane_id, left_lane_id) == OverlapInfo::Type::KMerge) {
        ADEBUG << "Ego lane merge left";
        Obstacle* obstacle_in_left_ref = nullptr;
        SLBoundary obstacle_sl_boundary_left;
        obstacle_in_left_ref =
            left_reference_line_info->path_decision()->Find(obstacle_ptr->id());
        if (obstacle_in_left_ref) {
          obstacle_sl_boundary_left = obstacle_in_left_ref->sl_boundary();
          if (left_reference_line_info->reference_line().IsOnLane(
                  obstacle_sl_boundary_left) &&
              ego_start_s - st_graph_config_.ignore_back_obstacle_distance() <
                  obs_end_s) {
            ADEBUG << "NOT ignore obstacle in left merged lane";
            return false;
          }
        }
      }
    }
    if (right_reference_line_info != nullptr) {
      std::string right_lane_id = right_reference_line_info->path_id();
      if (RoadTopologyHelper::Instance()->OverlapType(
              ego_lane_id, right_lane_id) == OverlapInfo::Type::KMerge) {
        ADEBUG << "Ego lane merge right";
        Obstacle* obstacle_in_right_ref = nullptr;
        SLBoundary obstacle_sl_boundary_right;
        obstacle_in_right_ref =
            right_reference_line_info->path_decision()->Find(
                obstacle_ptr->id());
        if (obstacle_in_right_ref) {
          obstacle_sl_boundary_right = obstacle_in_right_ref->sl_boundary();
          if (right_reference_line_info->reference_line().IsOnLane(
                  obstacle_sl_boundary_right) &&
              ego_start_s - st_graph_config_.ignore_back_obstacle_distance() <
                  obs_end_s) {
            ADEBUG << "NOT ignore obstacle in right merged lane";
            return false;
          }
        }
      }
    }

    if (ego_start_s < obs_end_s) {
      ADEBUG << "obstacle NOT in current lane, in front of ego, NOT ignore";
      return false;
    }
    ADEBUG << "obstacle NOT in current lane, behind ego, ignore";
    return true;
  }
  return true;
}

void StBoundaryMapper::PostProcess() {
  // post process
  ADEBUG << "st_boundary size: " << st_boundarys_.size();
  auto compare = [](std::shared_ptr<STBoundary> first, std::shared_ptr<STBoundary> second) {
    return std::fabs(first->bottom_left_point().t() - second->bottom_left_point().t()) > 0.1 ? 
      first->bottom_left_point().t() < second->bottom_left_point().t() : 
      first->bottom_left_point().s() < second->bottom_left_point().s();
  };
  std::sort(st_boundarys_.begin(), st_boundarys_.end(), compare);
  // front st_boundary 
  auto front_boundary = st_boundarys_.front();
  double start_t = front_boundary->bottom_left_point().t();
  int start_index = 0;
  for (const auto boundary : st_boundarys_) {
    if (boundary->is_leading_vehicle()) {
      start_index++;
      continue;
    } else {
      front_boundary = boundary;
      start_t = boundary->bottom_left_point().t();
      break;
    }
  }
  ADEBUG << "id: " << front_boundary->id() 
         << "start_t: " << start_t
         << "start_index: " << start_index;

  if (start_t > 0.5) {
    return;
  }
  for (int i = start_index + 1; i < st_boundarys_.size(); ++i) {
    ADEBUG << "i: " << i << "st_boundary: id " << st_boundarys_.at(i)->id()
           << " start_t: " << st_boundarys_.at(i)->bottom_left_point().t()
           << " start_s: " << st_boundarys_.at(i)->bottom_left_point().s()
           << " end_t: " << st_boundarys_.at(i)->bottom_right_point().t()
           << " end_s: " << st_boundarys_.at(i)->bottom_right_point().s();
    if (st_boundarys_[i]->is_leading_vehicle()) {
      continue;
    }

    if (st_boundarys_[i]->bottom_left_point().s() < front_boundary->bottom_left_point().s() ||
        st_boundarys_[i]->bottom_right_point().s() < front_boundary->bottom_right_point().s()) {
      continue;
    }
    if (st_boundarys_[i]->bottom_right_point().t() - front_boundary->bottom_right_point().t() < 0.1 &&
        st_boundarys_[i]->bottom_right_point().s() - front_boundary->bottom_right_point().s() > -1.0) {
      Obstacle* obstacle_ptr = nullptr;
      if (st_boundarys_[i]->is_leading_vehicle()) {
        obstacle_ptr = LeadVehicle::Instance()->obstacle_ptr().get();
      } else {
        obstacle_ptr = reference_line_info_->path_decision()->Find(st_boundarys_[i]->id());
      }
      
      if (!obstacle_ptr) {
        ADEBUG << "can not find obstacle: " << st_boundarys_[i]->id();
      } else {
        ADEBUG << "erase st_boundary: " << st_boundarys_[i]->id();
        obstacle_ptr->EraseStBoundary();
      }
      continue;
    }
    if (st_boundarys_[i]->bottom_right_point().t() - st_boundarys_[i - 1]->bottom_right_point().t() < 0.1 &&
        st_boundarys_[i]->bottom_right_point().s() - st_boundarys_[i - 1]->bottom_right_point().s() > -1.0) {
      Obstacle* obstacle_ptr = nullptr;
      if (st_boundarys_[i]->is_leading_vehicle()) {
        obstacle_ptr = LeadVehicle::Instance()->obstacle_ptr().get();
      } else {
        obstacle_ptr = reference_line_info_->path_decision()->Find(st_boundarys_[i]->id());
      }
      if (!obstacle_ptr) {
        ADEBUG << "can not find obstacle: " << st_boundarys_[i]->id();
      } else {
        ADEBUG << "erase st_boundary: " << st_boundarys_[i]->id();
        obstacle_ptr->EraseStBoundary();
      }
    }
  }
}

bool StBoundaryMapper::HasKmergeOrRightTurnLane() {
  auto left_reference_line_info = frame_->GetLeftReferenceLineInfo();
  auto right_reference_line_info = frame_->GetRightReferenceLineInfo();
  std::string ego_lane_id = reference_line_info_->path_id();
  if (reference_line_info_->reference_line().lane_type() ==
          pnc::LaneType::LAT_RIGHT_TURN_LANE) {
      ADEBUG << "In right turn lane.";
      return true;
  }
  if (left_reference_line_info == nullptr && right_reference_line_info == nullptr) {
      ADEBUG << "Not has left && right lane.";
      return false;
  }
  if (left_reference_line_info != nullptr) {
    std::string left_lane_id = left_reference_line_info->path_id();
    if (RoadTopologyHelper::Instance()->OverlapType(ego_lane_id, left_lane_id)
            == OverlapInfo::Type::KMerge) {
      ADEBUG << "Ego lane merge left.";
      return true;
    }
  }
  if (right_reference_line_info != nullptr) {
    std::string right_lane_id = right_reference_line_info->path_id();
    if (RoadTopologyHelper::Instance()->OverlapType(ego_lane_id, right_lane_id)
            == OverlapInfo::Type::KMerge) {
      ADEBUG << "Ego lane merge right.";
      return true;
    }
  }
  return false;
}

void StBoundaryMapper::ComputeLVSTBoundary(Obstacle* const obstacle_ptr) {
  std::vector<STPoint> upper_st_points;
  std::vector<STPoint> lower_st_points;
  if (!GetLVOverlapBoundaryPoints(path_data_.planned_path(), *obstacle_ptr,
                                &upper_st_points, &lower_st_points)) {
    AINFO << "Failed get overlap boundary points";
    return;
  }

  STBoundary st_boundary = STBoundary::CreateInstance(
      lower_st_points, upper_st_points);
  // ADEBUG << "st_boundary is empty: " << st_boundary.IsEmpty();
  st_boundary.set_is_leading_vehicle(true);
  st_boundary.set_id(obstacle_ptr->id());
  st_boundary.set_longitudinal_distance_buffer(
      PlatoonInstruction::Instance()->command().min_safe_following_distance());
  obstacle_ptr->set_st_boundary(st_boundary);
  st_boundarys_.emplace_back(std::make_shared<STBoundary>(st_boundary));
  return;
}

bool StBoundaryMapper::GetLVOverlapBoundaryPoints(
    const std::vector<pnc::PathPoint>& planned_path, const Obstacle& obstacle,
    std::vector<STPoint>* const upper_st_points,
    std::vector<STPoint>* const lower_st_points) {
  double init_s = planned_path.front().s();
  double end_s = planned_path.back().s();
  double distance = 0.0;
  //preprocess
  double init_s_frenet_point = path_data_.frenet_points().front().s();
  auto obs_position = obstacle.perception_obstacle().position();

  pnc::SLPoint obs_sl_point;
  reference_line_info_->reference_line().XYToSL(
      {obs_position.x(), obs_position.y()}, &obs_sl_point);


  // if (IgnoreBackObstacles(&obstacle)) {
  //   ADEBUG << "Ignore back obstacle";
  //   return (lower_st_points->size() > 1 && upper_st_points->size() > 1);
  // }

  double truck_x = pnc::TruckStateProvider::tractor_x();
  double truck_y = pnc::TruckStateProvider::tractor_y();
  double truck_heading = pnc::TruckStateProvider::tractor_heading();
  double front_edge_to_center = truck_config_.trailer_config().front_edge_to_center();

  pnc::Vec2d truck_xy(truck_x + front_edge_to_center * std::cos(truck_heading), 
                      truck_y + front_edge_to_center * std::sin(truck_heading));
  pnc::SLPoint truck_sl;
  reference_line_info_->reference_line().XYToSL(truck_xy, &truck_sl);
  ADEBUG << "obs_sl_point.s(), init_s_frenet_point: " 
         << obs_sl_point.s() << ", " 
         << init_s_frenet_point;
         
  ADEBUG << "LeadVehicle trajectroy size = " <<  LeadVehicle::Instance()->prediction_trajectroy().size();

  if (internal_->planning_status().platooning_status().pattern_type() == PatternType::AUTONOMY &&
      LeadVehicle::Instance()->prediction_trajectroy().size() > 2 &&
      LeadVehicle::Instance()->obstacle_ptr()->HasTrajectory()) {
    ADEBUG << "pattern_type : AUTONOMY";
    pnc::Trajectory lead_vehicle_trajectory = LeadVehicle::Instance()->obstacle_ptr()->trajectory();
    // for (pnc::TrajectoryPoint& lead_traj_point : lead_vehicle_trajectory) {
    for (int i = 0;i < lead_vehicle_trajectory.trajectory_point_size(); ++i) {
      const auto& lead_traj_point = lead_vehicle_trajectory.trajectory_point(i);
      double traj_point_time = lead_traj_point.relative_time();
      // double lead_traj_x = lead_traj_point.path_point().x();
      // double lead_traj_y = lead_traj_point.path_point().y();
      // auto match_point = pnc::PathMatcher::MatchToPath(
      //     path_data_.planned_path(), lead_traj_x, lead_traj_y);
      // ADEBUG << "match_point: " << match_point.x() << ", " << match_point.y();

      const pnc::Box2d& obs_box = obstacle.GetBoundingBox(lead_traj_point);
      ADEBUG << "obs_box: " << obs_box.DebugString();
      // if (!CheckOverlap(match_point, obs_box)) {
      //   ADEBUG << "lead vehicle trajectory point is out of range";
      //   continue;
      // }
      for (double pt_s = init_s; pt_s <= end_s; pt_s += distance) {
        pnc::PathPoint path_point;
        if (!path_data_.GetPathPointByS(pt_s, &path_point)) {
          return false;
        }
        distance = CalculateBoxDistance(path_point, obs_box);
        // ADEBUG << "The distance between path_point_s: " << pt_s
        //        << " and obs id: " << obstacle.id()
        //        << " 's trajectory point: " << i << " is: " << distance;
        if (distance <= kDoubleEpsilon) {
          // ADEBUG << "collision point s:" << pt_s;
          bool find_low = false;
          bool find_up = false;
          double backward_distance = -kMinSampleDistance;
          double forward_distance = truck_config_.tractor_config().length() +
                                    obs_box.length();
          if (frame_->truck_state().trailer_jointed()) {
            forward_distance += truck_config_.trailer_config().length();
          }
          double fine_tuning_step_length = 0.1;
          double lower_s = std::fmax(0.0, pt_s + backward_distance);
          double upper_s = pt_s + forward_distance;

          while (lower_s < upper_s) {
            if (find_low && find_up) {
              break;
            }
            if (!find_low) {
              pnc::PathPoint path_point;
              if (!path_data_.GetPathPointByS(lower_s, &path_point)) {
                return false;
              }
              if (!CheckOverlap(path_point, obs_box)) {
                lower_s += fine_tuning_step_length;
              } else {
                find_low = true;
                // ADEBUG << "lower path_point: "
                //        << " traj_point_time: " << traj_point_time
                //        << " x: " << path_point.x() << "  y: " << path_point.y()
                //        << "  z: " << path_point.z()
                //        << "  theta: " << path_point.theta()
                //        << "  k: " << path_point.kappa()
                //        << "  dk: " << path_point.dkappa()
                //        << "  ddk: " << path_point.ddkappa()
                //        << "  s: " << path_point.s()
                //        << "  theta_sub: " << path_point.theta_sub() << "\n";
              }
            }
            if (!find_up) {
              pnc::PathPoint path_point;
              if (!path_data_.GetPathPointByS(upper_s, &path_point)) {
                return false;
              }
              if (!CheckOverlap(path_point, obs_box)) {
                upper_s -= fine_tuning_step_length;
              } else {
                find_up = true;
                // ADEBUG << "upper path_point: "
                //        << " traj_point_time: " << traj_point_time
                //        << " x: " << path_point.x() << "  y: " << path_point.y()
                //        << "  z: " << path_point.z()
                //        << "  theta: " << path_point.theta()
                //        << "  k: " << path_point.kappa()
                //        << "  dk: " << path_point.dkappa()
                //        << "  ddk: " << path_point.ddkappa()
                //        << "  s: " << path_point.s()
                //        << "  theta_sub: " << path_point.theta_sub() << "\n";
              }
            }
          }
          // lower_s = std::fmin(path_data_.TotalLength(), lower_s);
          upper_s = std::fmin(path_data_.TotalLength(), upper_s);
          upper_s = std::fmax(upper_s, lower_s);
          if (find_low && find_up) {
            ADEBUG << "traj_point_time: " << traj_point_time  << ", and upper_s, lower_s: " << upper_s << ", " << lower_s;
            lower_st_points->emplace_back(STPoint(lower_s, traj_point_time));
            upper_st_points->emplace_back(STPoint(upper_s, traj_point_time));
          }
          break;
        }
        distance = std::fmax(distance, kMinSampleDistance);
      }
    }
  }

  if (internal_->planning_status().platooning_status().pattern_type() == PatternType::PLATOON &&
      LeadVehicle::Instance()->prediction_trajectroy().size() > 2 &&
      LeadVehicle::Instance()->obstacle_ptr()->HasTrajectory()) {
    ADEBUG << "pattern_type : PLATOON";
    pnc::Trajectory lead_vehicle_trajectory = LeadVehicle::Instance()->obstacle_ptr()->trajectory();
    // for (pnc::TrajectoryPoint& lead_traj_point : lead_vehicle_trajectory) {
    static double pre_lead_vehicle_traj_point_x;
    for (int i = 0; i < lead_vehicle_trajectory.trajectory_point_size(); ++i) {
      const auto& lead_traj_point = lead_vehicle_trajectory.trajectory_point(i);
      double traj_point_time = lead_traj_point.relative_time();
      double lead_traj_x = lead_traj_point.path_point().x();
      double lead_traj_y = lead_traj_point.path_point().y();
      auto match_point = pnc::PathMatcher::MatchToPath(
          path_data_.planned_path(), lead_traj_x, lead_traj_y);
      // ADEBUG << "time: " << i * 0.5;
      // ADEBUG << "match_point: " << ", " << match_point.x() << ", " << match_point.y();
      pnc::SLPoint lead_veh_traj_sl_point;
      pnc::TrajectoryPoint lead_vehicle_traj_point;
      pnc::Vec2d lead_veh_xy(lead_traj_x, lead_traj_y);
      reference_line_info_->reference_line().XYToSL(
        lead_veh_xy, &lead_veh_traj_sl_point);
      // ADEBUG << "reference_line().length(): " << reference_line_info_->reference_line().length();
      // ADEBUG << "lead_traj_x, lead_traj_y: " << ", " << lead_traj_x << ", " << lead_traj_y;
      // ADEBUG << "lead_s, lead_l: " << lead_veh_traj_sl_point.s() << ", " << lead_veh_traj_sl_point.l();
      lead_veh_traj_sl_point.set_l(kDoubleEpsilon);
      pnc::Vec2d xy;
      reference_line_info_->reference_line().SLToXY(lead_veh_traj_sl_point, &xy);

      lead_vehicle_traj_point.mutable_path_point()->set_x(xy.x());
      lead_vehicle_traj_point.mutable_path_point()->set_y(xy.y());
      lead_vehicle_traj_point.mutable_path_point()->set_theta(lead_traj_point.path_point().theta());
      // ADEBUG << "lead_vehicle_traj_point(x, y): " 
      //        << lead_vehicle_traj_point.path_point().x() << ", "
      //        << lead_vehicle_traj_point.path_point().y();

      // if (std::abs(lead_vehicle_traj_point.path_point().x()-pre_lead_vehicle_traj_point_x) < 5.0 &&
      //     LeadVehicle::Instance()->speed() > 16.67) {
      //   ADEBUG << "lead veh traj far than planned path";
      //   continue;
      // }

      const pnc::Box2d& obs_box = obstacle.GetBoundingBox(lead_vehicle_traj_point);
      // ADEBUG << "obs_box: " << obs_box.DebugString();
      if (!CheckOverlap(match_point, obs_box)) {
        if (obstacle.is_lead_vehicle()) {
          // Force project leader vehicle's match_point.s onto ST boundary
          if (match_point.s() >= init_s && match_point.s() <= end_s) {
            double force_lower_s = std::fmax(0.0, match_point.s() - obs_box.length() * 0.5);
            double force_upper_s = std::fmin(path_data_.TotalLength(),
                                             match_point.s() + obs_box.length() * 0.5);
            force_upper_s = std::fmax(force_upper_s, force_lower_s);
            lower_st_points->emplace_back(STPoint(force_lower_s, traj_point_time));
            upper_st_points->emplace_back(STPoint(force_upper_s, traj_point_time));
          }
        }
        continue;
      }
      double lower_s = 0.0;
      for (double pt_s = init_s; pt_s <= end_s; pt_s += distance) {
        pnc::PathPoint path_point;
        if (!path_data_.GetPathPointByS(pt_s, &path_point)) {
          return false;
        }
        distance = CalculateBoxDistance(path_point, obs_box);
        // ADEBUG << "distance: " << distance;
        // ADEBUG << "pt_s, path_point x: " << path_point.x();
        // ADEBUG << "The distance between path_point_s: " << pt_s
        //        << " and obs id: " << obstacle.id()
        //        << " 's trajectory point: " << i << " is: " << distance;
        if (distance <= kDoubleEpsilon) {
          // ADEBUG << "collision point s:" << pt_s;
          bool find_low = false;
          bool find_up = false;
          double backward_distance = -kMinSampleDistance;
          double forward_distance = truck_config_.tractor_config().length() +
                                    obs_box.length();
          if (frame_->truck_state().trailer_jointed()) {
            forward_distance += truck_config_.trailer_config().length();
          }
          double fine_tuning_step_length = 0.1;
          lower_s = std::fmax(0.0, pt_s + backward_distance);
          double upper_s = pt_s + forward_distance;

          while (lower_s < upper_s) {
            if (find_low && find_up) {
              break;
            }
            if (!find_low) {
              pnc::PathPoint path_point;
              if (!path_data_.GetPathPointByS(lower_s, &path_point)) {
                return false;
              }
              if (!CheckOverlap(path_point, obs_box)) {
                lower_s += fine_tuning_step_length;
              } else {
                find_low = true;
                // ADEBUG << "lower path_point: "
                //        << " traj_point_time: " << traj_point_time
                //        << "  s: " << path_point.s();
              }
            }
            if (!find_up) {
              pnc::PathPoint path_point;
              if (!path_data_.GetPathPointByS(upper_s, &path_point)) {
                return false;
              }
              if (!CheckOverlap(path_point, obs_box)) {
                upper_s -= fine_tuning_step_length;
              } else {
                find_up = true;
                // ADEBUG << "upper path_point: "
                //        << " traj_point_time: " << traj_point_time
                //        << "  s: " << path_point.s();
              }
            }
          }
          // lower_s = std::fmin(path_data_.TotalLength(), lower_s);
          upper_s = lower_s + obs_box.length();
          upper_s = std::fmin(path_data_.TotalLength(), upper_s);
          upper_s = std::fmax(upper_s, lower_s);
          if (upper_s > path_data_.TotalLength() + kDoubleEpsilon) {
            break;
          }
          if (find_low && find_up) {
            ADEBUG << "traj_point_time: " << traj_point_time
                   << ", and upper_s, lower_s: " << upper_s << ", " << lower_s;
            lower_st_points->emplace_back(STPoint(lower_s, traj_point_time));
            upper_st_points->emplace_back(STPoint(upper_s, traj_point_time));
            pre_lead_vehicle_traj_point_x = lead_vehicle_traj_point.path_point().x();
          }
          break;
        }
        distance = std::fmax(distance, kMinSampleDistance);
      }
      init_s = lower_s;
    }
  }

  return (lower_st_points->size() > 1 && upper_st_points->size() > 1);
}


} // namespace planning
} // namespace deepway

