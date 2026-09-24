/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "safety_monitor.h"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "common/file/file.h"
#include "common/logger.h"
#include "common/math/box2d.h"
#include "common/math/math_utils.h"
#include "common/safety_monitor_gflags.h"
#include "common/time/time.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"

namespace deepway {
namespace safety {

namespace {

constexpr double kHardSteeringRadToDeg = 180.0 / 3.14159265358979323846;
constexpr double kDefaultSteerRatio = 24.85;
constexpr double kDefaultWheelBaseM = 5.9;
constexpr double kDefaultMaxSteerAngleDeg = 900.0;
constexpr double kDefaultMaxSteerRateDps = 200.0;
constexpr double kKappaMinSpeedMps = 0.5;
constexpr double kAngleKinematicMargin = 1.35;
constexpr double kAngleStraightDeadbandDeg = 40.0;

double InterpolateLookup(const google::protobuf::RepeatedField<double>& xs,
                         const google::protobuf::RepeatedField<double>& ys,
                         const int table_size, const double x,
                         const double fallback) {
  int n = std::min(xs.size(), ys.size());
  if (table_size > 0) {
    n = std::min(n, table_size);
  }
  std::vector<std::pair<double, double>> pts;
  pts.reserve(static_cast<size_t>(n));
  for (int i = 0; i < n; ++i) {
    if (std::isfinite(xs.Get(i)) && std::isfinite(ys.Get(i))) {
      pts.emplace_back(xs.Get(i), ys.Get(i));
    }
  }
  if (pts.empty()) {
    return fallback;
  }
  std::sort(pts.begin(), pts.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });
  if (x <= pts.front().first) {
    return pts.front().second;
  }
  if (x >= pts.back().first) {
    return pts.back().second;
  }
  for (size_t i = 1; i < pts.size(); ++i) {
    if (x <= pts[i].first) {
      const double x0 = pts[i - 1].first;
      const double y0 = pts[i - 1].second;
      const double x1 = pts[i].first;
      const double y1 = pts[i].second;
      const double dx = x1 - x0;
      const double t = dx > 1.0e-9 ? (x - x0) / dx : 0.0;
      return y0 + t * (y1 - y0);
    }
  }
  return pts.back().second;
}

double DefaultSteerRateLimitDps(const double speed_kph,
                                const double max_rate_dps) {
  // Designed vs control steer_rate_bound (9-20kph:200, 30-40kph:100, 50kph:60).
  const std::vector<std::pair<double, double>> table = {
      {0.0, 1.00},  {10.0, 1.00}, {20.0, 1.00}, {30.0, 0.75},
      {40.0, 0.70}, {50.0, 0.45}, {70.0, 0.35}, {90.0, 0.275},
      {110.0, 0.225}};
  if (speed_kph <= table.front().first) {
    return max_rate_dps * table.front().second;
  }
  if (speed_kph >= table.back().first) {
    return max_rate_dps * table.back().second;
  }
  for (size_t i = 1; i < table.size(); ++i) {
    if (speed_kph <= table[i].first) {
      const double x0 = table[i - 1].first;
      const double y0 = table[i - 1].second;
      const double x1 = table[i].first;
      const double y1 = table[i].second;
      const double t = (x1 - x0) > 1.0e-9 ? (speed_kph - x0) / (x1 - x0) : 0.0;
      return max_rate_dps * (y0 + t * (y1 - y0));
    }
  }
  return max_rate_dps * table.back().second;
}

double DefaultSteerAngleLimitDeg(const double abs_kappa,
                                 const double wheel_base_m,
                                 const double steer_ratio,
                                 const double max_steer_deg) {
  const double kinematic_sw_deg =
      std::atan(wheel_base_m * abs_kappa) * steer_ratio * kHardSteeringRadToDeg;
  return std::min(max_steer_deg,
                  kinematic_sw_deg * kAngleKinematicMargin +
                      kAngleStraightDeadbandDeg);
}

}  // namespace

bool SafetyMonitor::Init(const std::string& proto_config_file_path) {
  if (!pnc::File::GetProtoConfig<SafetyMonitorConfig>(proto_config_file_path,
                                                      &config_)) {
    AINFO << "proto_config_file_path: " << proto_config_file_path;
    AERROR << "safety monitor init failed.";
    return false;
  };
  AINFO << "safety monitor config: " << config_.DebugString();
  return true;
}

bool SafetyMonitor::Process(const LocalView& local_view, pnc::SafetyOutput* const safety) {
  sequence_num_++;
  AINFO << " ================ safety sequence_num: " << sequence_num_;

  // Alarm::Instance()->clear();
  local_view_ = local_view;
  FillHeader(safety);

  // const double start_timestamp = pnc::Time::NowInSeconds();

  if (!IsHNPStatusReady()) {
    AINFO << "HNP status not ready !";
    safety->set_risk_type(pnc::SafetyOutput::NO_RISK_TYPE);
    safety->set_risk_level(pnc::SafetyOutput::NO_RISK);
    return true;
  }

  // 1. check input
  if (!CheckInput()) {
    AERROR << "LocalView Input Check Failed.";
    safety->set_error_code(pnc::SafetyOutput::CHECK_INPUT_ERROR);
    return false;
  }

  // update vehicle state
  bool status = pnc::TruckStateProvider::Update(
      *(local_view_.localization), *(local_view_.chassis_info),
      *(local_view_.trailer_detection));
  // update vehicle mass
  if (local_view_.control_command) {
    pnc::TruckStateProvider::UpdateVehicleMass(
        local_view_.control_command->vehicle_mass());
  }

  AINFO << "Update status: " << status;
  // if (!status) {
  //   AERROR << "Truck State Provider Update Failed.";
  //   safety->set_error_code(pnc::SafetyOutput::UPDATE_VEHICLE_STATE_ERROR);
  //   return false;
  // }

  // pnc::TruckState truck_state = pnc::TruckStateProvider::GetTruckState();
  // pnc::LocalizePose localize_pose = pnc::TruckStateProvider::localize_pose();

  // 1. check trajectory deviation 轨迹偏差监控（编队跟随模式）
  if (!CheckTrajectoryDeviation(safety)) {
    AERROR << "CheckTrajectoryDeviation Failed.";
    safety->set_error_code(
        pnc::SafetyOutput::CHECK_PLANNING_DEVIATE_ERROR);
  }

  // 2. check longitudinal safety based on planning trajectory 轨迹检查安全监控
  if (!CheckPlanningTrajectory(safety)) {
    AERROR << "CheckPlanningTrajectory Failed.";
    safety->set_error_code(pnc::SafetyOutput::CHECK_PLANNING_TRAJECTORY_ERROR);
  }

  // 3 check occ based planning trajectory 安全监控基于障碍物占用的轨迹检查
  if (!CheckOccPlanningTrajectory(safety)) {
    AERROR << "CheckOccPlanningTrajectory Failed.";
    safety->set_error_code(
        pnc::SafetyOutput::CHECK_OCC_PLANNING_TRAJECTORY_ERROR);
  }

  // 4. check planner sway 规划器摇摆
  if (!CheckPlanningPlannerSway(safety)) {
    AERROR << "CheckPlanningPlannerSway Failed.";
    safety->set_error_code(
        pnc::SafetyOutput::CHECK_PLANNING_PLANNER_SWAY_ERROR);
  }

  // 5. check planner crosslane 规划器变道
  if (!CheckPlanningPlannerCrosslane(safety)) {
    AERROR << "CheckPlanningPlannerCrosslane Failed.";
    safety->set_error_code(
        pnc::SafetyOutput::CHECK_PLANNING_PLANNER_CROSSLANE_ERROR);
  }

  // 6. check slippery road condition 路面打滑
  if (!CheckSlipperyRoadCondition(safety)) {
    AERROR << "CheckSlipperyRoadCondition Failed.";
    safety->set_error_code(pnc::SafetyOutput::CHECK_SLIPPERY_ROAD_ERROR);
  }

  // 7. check insufficient braking capacity 制动不足
  if (!CheckInsufficientBrakingCapacity(safety)) {
    AERROR << "CheckInsufficientBrakingCapacity Failed.";
    safety->set_error_code(pnc::SafetyOutput::CHECK_INSUFFICIENT_BRAKING_ERROR);
  }

  // 8. check vehicle drifting risk  甩尾
  if (!CheckVehicleDriftingCondition(safety)) {
    AERROR << "CheckVehicleDriftingCondition Failed.";
    safety->set_error_code(pnc::SafetyOutput::CHECK_VEHICLE_ROLLOVER_ERROR); //没有CHECK_VEHICLE_DRIFTING_ERROR定义
  }

  // 9. check vehicle rollover risk  侧翻
  if (!CheckVehicleRolloverCondition(safety)) {
    AERROR << "CheckVehicleRolloverCondition Failed.";
    safety->set_error_code(pnc::SafetyOutput::CHECK_VEHICLE_ROLLOVER_ERROR);
  }

  // 10. check hard steering 急打方向盘
  if (!CheckVehicleHardSteeringCondition(safety)) {
    AERROR << "CheckVehicleHardSteeringCondition Failed.";
  }

  if (safety->safety_monitor_debug().is_sway_brake() &&
      safety->risk_level() < pnc::SafetyOutput::IMMINENT_BRAKE) {
    safety->set_risk_type(pnc::SafetyOutput::PLANNING_PLANNER_SWAY_ERROR);
    safety->set_risk_level(pnc::SafetyOutput::IMMINENT_BRAKE);
  }

  AWARN << "safety_monitor process finished. risk_type=" << safety->risk_type()
         << ", risk_level=" << safety->risk_level();
  //
  InformationStatistics(safety);

  std::shared_ptr<pnc::SafetyOutput> safety_shared(safety, [](pnc::SafetyOutput*) {});
  safetymonitordiagnosis_.Proc(safety_shared);

  return true;
}

void SafetyMonitor::InformationStatistics(pnc::SafetyOutput* const safety) {
  auto risk_level = safety->risk_level();
  auto risk_type = safety->risk_type();

  if (risk_level == pnc::SafetyOutput::WARNING &&
      last_risk_level_ != pnc::SafetyOutput::WARNING) {
    if (risk_type == pnc::SafetyOutput::TRAJECTORY_OVERLAP_RISK) {
      check_planning_trajectory_warning_count_++;
    } else if (risk_type == pnc::SafetyOutput::OCC_TRAJECTORY_OVERLAP_RISK) {
      check_occ_planning_trajectory_warning_count_++;
    } else if (risk_type == pnc::SafetyOutput::VEHICLE_ROLLOVER_RISK) {
      check_vehicle_rollover_warning_count_++;
    } else if (risk_type == pnc::SafetyOutput::VEHICLE_DRIFTING_RISK) {
      check_vehicle_drifting_warning_count_++;
    } else if (risk_type == pnc::SafetyOutput::INSUFFICIENT_BRAKING_CAPACITY) {
      check_insufficient_braking_warning_count_++;
    } else if (risk_type == pnc::SafetyOutput::SLIPPERY_ROAD_RISK) {
      check_slippery_warning_count_++;
    } else if (risk_type == pnc::SafetyOutput::PLANNING_PLANNER_SWAY_ERROR) {
      check_planning_planner_sway_error_count_++;
    } else if (risk_type == pnc::SafetyOutput::PLANNING_PLANNER_CROSSLANE_ERROR) {
      check_planning_planner_crosslane_error_count_++;
    } else if (risk_type == pnc::SafetyOutput::TRAJECTORY_DEVIATE_RISK) {
      check_planning_trajectory_deviate_count_++;
    } else if (risk_type == pnc::SafetyOutput::VEHICLE_HARD_STEERING_RISK) {
      check_vehicle_hard_steering_warning_count_++;
    } else {
      check_unknown_type_count_++;
      AERROR << "detecte unknown risk_type. ";
    }
  }
  if (risk_level == pnc::SafetyOutput::IMMINENT_BRAKE &&
      last_risk_level_ != pnc::SafetyOutput::IMMINENT_BRAKE &&
      risk_type == pnc::SafetyOutput::PLANNING_PLANNER_SWAY_ERROR) {
    check_planning_planner_sway_brake_count_++;
  }
  last_risk_level_ = risk_level;
  AINFO << "check_planning_trajectory_warning_count: "
        << check_planning_trajectory_warning_count_
        << " , check_occ_planning_trajectory_warning_count: "
        << check_occ_planning_trajectory_warning_count_;
  AINFO << "check_planning_planner_sway_error_count: "
        << check_planning_planner_sway_error_count_
        << " , check_planning_planner_sway_brake_count: "
        << check_planning_planner_sway_brake_count_
        << " , check_planning_planner_crosslane_error_count: "
        << check_planning_planner_crosslane_error_count_;
  AINFO << "check_vehicle_rollover_warning_count: "
        << check_vehicle_rollover_warning_count_
        << " , check_vehicle_drifting_warning_count: "
        << check_vehicle_drifting_warning_count_;
  AINFO << "check_insufficient_braking_warning_count: "
        << check_insufficient_braking_warning_count_
        << " , check_slippery_warning_count: " 
        << check_slippery_warning_count_;
  AINFO << "check_planning_trajectory_deviate_count: "
        << check_planning_trajectory_deviate_count_
        << " , check_vehicle_hard_steering_warning_count: "
        << check_vehicle_hard_steering_warning_count_
        << " , check_unknown_type_count: "
        << check_unknown_type_count_;
}

bool SafetyMonitor::KeepActiveWithHold(bool is_active, double* start_time_ms) {
  if (is_active) {
    *start_time_ms = pnc::Time::NowInMilliSeconds();
  } else if (*start_time_ms > 0.0) {
    const double now = pnc::Time::NowInMilliSeconds();
    if ((now - *start_time_ms) < 2000.0) {
      is_active = true;
    } else {
      *start_time_ms = 0.0;
    }
  }
  return is_active;
}

bool SafetyMonitor::CheckPlanningTrajectory(pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_planning_trajectory()) {
    AINFO << "skip CheckPlanningTrajectory by config. ";
    return true;
  }

  double ego_speed = pnc::TruckStateProvider::speed();
  // AINFO << "CheckPlanningTrajectory ego_speed= " << ego_speed << " m/s";
  if (ego_speed < 1.38) {
    // AINFO << "CheckPlanningTrajectory vehicle is stop." << ego_speed << " m/s";
    return true;
  }

  // Check Generated Trajectory with predicted obstacles
  auto prediction_obstacles =
      local_view_.prediction_obstacles->prediction_obstacle();

  if (prediction_obstacles.empty()) {
    // AINFO << "CheckPlanningTrajectory no obstacles in road.";
    // safety->set_error_code(pnc::SafetyOutput::CHECK_INPUT_ERROR);
    return true;
  }

  auto debug = safety->mutable_safety_monitor_debug();

  auto planned_trajectory = local_view_.adc_trajectory->trajectory_point();
  // double total_path_time = local_view_.adc_trajectory->total_path_time();

  if (planned_trajectory.empty()) {
    AINFO << "CheckPlanningTrajectory planned trajectory is empty.";
    safety->set_error_code(pnc::SafetyOutput::PLANNED_TRAJECTORY_EMPTY_ERROR);

    return true;
  }

  const double task_start_time = pnc::Time::NowInMilliSeconds();

  const auto& truck_config = pnc::TruckConfigProvider::GetConfig();

  const double vehicle_length = truck_config.tractor_config().length();
  const double vehicle_width = truck_config.tractor_config().width();
  wheel_base_tractor_ = truck_config.tractor_config().wheel_base();

  const double roh_tractor =
      truck_config.tractor_config().back_overhang_length();
  double last_relative_time_ =  -1.0;
  for (auto trajectory_point : planned_trajectory) {  // trajectory_point
    is_overlap_ = false;

    // find relative time larger than zero
    relative_time_ = trajectory_point.relative_time();
    // AINFO << "CheckPlanningTrajectory_relative_time: " << relative_time_;
    if (relative_time_ < 0.0) {
      // AINFO << "CheckPlanningTrajectory relative less than zero";
      continue;
    }
    if (relative_time_ > config_.kobj_relative_time()) {
      // AINFO << "CheckPlanningTrajectory relative greater than three";
      continue;
    } 
    if (relative_time_ - last_relative_time_ <= 0.5) {
      // AINFO << "CheckPlanningTrajectory two points too near.";
      continue;
    }
    last_relative_time_ = relative_time_;

    // generated vehicle box
    double vehicle_center_theta = trajectory_point.path_point().theta();
    double vehicle_center_x =
        trajectory_point.path_point().x() +
        (vehicle_length / 2.0 - roh_tractor) * std::cos(vehicle_center_theta);
    double vehicle_center_y =
        trajectory_point.path_point().y() +
        (vehicle_length / 2.0 - roh_tractor) * std::sin(vehicle_center_theta);

    auto vehicle_box =
        pnc::Box2d(vehicle_center_x, vehicle_center_y, vehicle_center_theta,
                   vehicle_length, vehicle_width);
    int obstacle_num = 0;
    for (auto prediction_obstacle : prediction_obstacles) {
      obstacle_num++;
      //==================== bbbbbb ====================
      const double obstacle_length =
          prediction_obstacle.perception_obstacle().length();
      const double obstacle_width =
          prediction_obstacle.perception_obstacle().width();
      const double obstacle_theta =
          prediction_obstacle.perception_obstacle().heading();

      if (prediction_obstacle.prediction_trajectory().empty()) {
        auto obstacle_box =
            pnc::Box2d(prediction_obstacle.perception_obstacle().position().x(),
                       prediction_obstacle.perception_obstacle().position().y(),
                       obstacle_theta, obstacle_length, obstacle_width);

        if (vehicle_box.IsOverlap(obstacle_box)) {
          AINFO << "CheckPlanningTrajectory vehicle_box overlap obstacle_box. ";
          AINFO << "CheckPlanningTrajectory relative_time=" << relative_time_
                 << ", vehicle_center_x=" << vehicle_center_x
                 << ", vehicle_center_y=" << vehicle_center_y
                 << ", vehicle_length=" << vehicle_length
                 << ", vehicle_width=" << vehicle_width;
          AINFO << "CheckPlanningTrajectory obstacle_id=" << prediction_obstacle.perception_obstacle().id()
                 << ", stab_point_x=" << prediction_obstacle.perception_obstacle().position().x()
                 << ", stab_point_y=" << prediction_obstacle.perception_obstacle().position().y()
                 << ", obstacle_length=" << obstacle_length
                 << ", obstacle_width=" << obstacle_width
                 << ", obstacle_theta="<< obstacle_theta;
          is_overlap_ = true;
          debug->set_target_obstacle_id(
              prediction_obstacle.perception_obstacle().id());
          debug->set_target_obstacle_lon_distance(
              prediction_obstacle.perception_obstacle().position().x());
          break;
        }
        break;

      } else {
        int trajectory_num = 0;
        for (auto obs_prediction_trajectory : prediction_obstacle.prediction_trajectory()) {
          trajectory_num++;
          //==================== aaaaa //====================
          // PredictionTrajectory
          int point_num = 0;
          for (auto point : obs_prediction_trajectory.trajectory().trajectory_point())  // point
          {
            point_num++;
              // AINFO << "CheckPlanningTrajectory_obstacle_num= " << obstacle_num << "trajectory_num= " << trajectory_num << "point_num= " << point_num << ", point.path_point().x(): " << point.path_point().x();

            if (point.path_point().x() < 0) {
              // AINFO << "CheckPlanningTrajectory_point.path_point().x(): " << point.path_point().x();
              break;
            }
            
            // AINFO << "CheckPlanningTrajectory_point_relative_time: " << point.relative_time();
            if (point.relative_time() < std::max((relative_time_ - 0.5),0.0)) {
              continue;
            }

            // generated obs box
            double point_x = point.path_point().x();
            if (config_.kobj_relative_time() >= 5.0){
              point_x = point.path_point().x() - 20.0;
            }
            auto obstacle_box = pnc::Box2d(
                point_x, point.path_point().y(),
                point.path_point().theta(), obstacle_length, obstacle_width);

            if (vehicle_box.IsOverlap(obstacle_box)) {
              AINFO << "CheckPlanningTrajectory predicted vehicle_box overlap obstacle_box. ";
              AINFO << "CheckPlanningTrajectory: relative_time=" << relative_time_
                 << ", vehicle_center_x=" << vehicle_center_x
                 << ", vehicle_center_y=" << vehicle_center_y
                 << ", vehicle_length=" << vehicle_length
                 << ", vehicle_width=" << vehicle_width;
              AINFO << "CheckPlanningTrajectory: obstacle_id=" << prediction_obstacle.perception_obstacle().id()
                 << ", pre_point_x=" << point_x
                 << ", pre_point_y=" << point.path_point().y()
                 << ", obstacle_length=" << obstacle_length
                 << ", obstacle_width=" << obstacle_width
                 << ", obstacle_theta=" << point.path_point().theta();
              is_overlap_ = true;
              debug->set_target_obstacle_id(
                  prediction_obstacle.perception_obstacle().id());
              debug->set_target_obstacle_lon_distance(
                  prediction_obstacle.perception_obstacle().position().x());
              break;
            }
            break;
          }  // trajectory_point

          if (is_overlap_) {
            break;
          }
          //==================== aaaaa //====================
        }  // PredictionTrajectory

      }  // no Trajectory

      if (is_overlap_) {
        break;
      }

      //==================== bbbbbb ====================
    }

    if (is_overlap_) {
      break;
    }

  }  // trajectory_point

  if (is_overlap_) {
    is_overlap_timer_++;
    AINFO << "CheckPlanningTrajectory_is_overlap_timer: " << is_overlap_timer_;
  } else {
    is_overlap_timer_ = 0;
  }

  debug->set_is_overlap(is_overlap_);
  debug->set_is_overlap_timer(is_overlap_timer_);

  bool active = KeepActiveWithHold(
      is_overlap_timer_ >= config_.is_overlap_timer(), &active_start_time_ms_);
  if (active) {
    AWARN << "CheckPlanningTrajectory planned trajectory overlap with obstacles.";
    safety->set_risk_type(pnc::SafetyOutput::TRAJECTORY_OVERLAP_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
  }

  const double task_end_time = pnc::Time::NowInMilliSeconds();
  ADEBUG << "CheckPlanningTrajectory cost time: "
         << task_end_time - task_start_time;

  return true;
}

bool SafetyMonitor::CheckOccPlanningTrajectory( pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_occ_planning_trajectory()) {
    AINFO << "skip CheckOccPlanningTrajectory by config. ";
    return true;
  }
  auto debug = safety->mutable_safety_monitor_debug();
  auto occ_obstacles = local_view_.occ_obstacles->occ_obstacles();

  if (!local_view_.occ_obstacles->has_header()) {
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR);
    AINFO << "CheckOccPlanningTrajectory no occ.";
    return true;
  }

  if (occ_obstacles.empty()) {
    // safety->set_error_code(pnc::SafetyOutput::CHECK_INPUT_ERROR);
    AINFO << "CheckOccPlanningTrajectory no occ detection in road.";
    return true;
  }

  auto planned_trajectory = local_view_.adc_trajectory->trajectory_point();

  if (planned_trajectory.empty()) {
    safety->set_error_code(pnc::SafetyOutput::PLANNED_TRAJECTORY_EMPTY_ERROR);
    AINFO << "CheckOccPlanningTrajectory planned trajectory is empty.";
    return true;
  }

  auto map_mark_info = local_view_.mapmark_info;
  if (map_mark_info && map_mark_info->has_header()) {
    if (map_mark_info->toll_warning_state() >= pnc::MapmarkInfo::APPROACH &&
        map_mark_info->toll_distance() < 100.0) {
      vehicle_in_toll_station_ = true;
      AINFO << "CheckOccPlanningTrajectory vehicle in toll in map.";
    }
  }

  if (FLAGS_vehicle_in_toll_station) {
    vehicle_in_toll_station_ = true;  // read from map
    AINFO << "CheckOccPlanningTrajectory vehicle in toll for debug.";
  }

  auto control_command = local_view_.localization;
  if (!control_command->has_header()) {
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_CONTROL_CMD_ERROR);
    return true;
  }

  double ego_speed = pnc::TruckStateProvider::speed();
  if ((ego_speed * 3.6) > config_.occ_speed_threshold()) {
    // AINFO << "CheckOccPlanningTrajectory vehicle speed too high. " << ego_speed << " m/s";
    return true;
  }
  if (ego_speed < 1.38) {
    // AINFO << "CheckPlanningTrajectory vehicle is stop." << ego_speed << " m/s";
    return true;
  }

  const double task_start_time = pnc::Time::NowInMilliSeconds();

  const auto& truck_config = pnc::TruckConfigProvider::GetConfig();

  const double vehicle_length = truck_config.tractor_config().length();
  const double vehicle_width = truck_config.tractor_config().width();
  // const double wheel_base_tractor =
  // truck_config.tractor_config().wheel_base();

  const double roh_tractor =
      truck_config.tractor_config().back_overhang_length();
  double last_relative_time_occ_ = -1.0;
  double last_path_point_x_ = -0.5;
  for (auto trajectory_point : planned_trajectory) {  // trajectory_point
    is_overlap_occ_ = false;
    // find relative time larger than zero
    relative_time_ = trajectory_point.relative_time();
    // AINFO << "CheckOccPlanningTrajectory_relative_time_: " << relative_time_;
    if (relative_time_ < 0.0) {
      // AINFO << "CheckOccPlanningTrajectory relative less than zero";
      continue;
    }
    if (relative_time_ > config_.kocc_relative_time()) {
      // AINFO << "CheckOccPlanningTrajectory relative large than 1.5s";
      continue;
    } 
    if (trajectory_point.path_point().x() > 25.0) {
      // AINFO << "CheckOccPlanningTrajectory trajectory point x large than 25.0";
      continue;
    }
    if (relative_time_ - last_relative_time_occ_ <= 0.08) {
      // AINFO << "CheckOccPlanningTrajectory two points too near.";
      continue;
    }
    last_relative_time_occ_ = relative_time_;
    if (std::fabs(trajectory_point.path_point().x() - last_path_point_x_) < 0.2) {
      // AINFO << "CheckOccPlanningTrajectory two position too near.";
      continue;
    }
    last_path_point_x_ = trajectory_point.path_point().x();

    // generated vehicle box
    double vehicle_center_theta = trajectory_point.path_point().theta();
    double vehicle_center_x =
        trajectory_point.path_point().x() +
        (vehicle_length / 2.0 - roh_tractor) * std::cos(vehicle_center_theta);
    double vehicle_center_y =
        trajectory_point.path_point().y() +
        (vehicle_length / 2.0 - roh_tractor) * std::sin(vehicle_center_theta);

    auto vehicle_box =
        pnc::Box2d(vehicle_center_x, vehicle_center_y, vehicle_center_theta,
                   vehicle_length, vehicle_width);
    // AINFO << "CheckOccPlanningTrajectory: vehicle_length: " << vehicle_length
    //       << " ,vehicle_width: " << vehicle_width;
    
    for (const auto& occ_obstacle : occ_obstacles) {
      const auto& velocity_x = occ_obstacle.velocity().x();
      const auto& velocity_y = (std::abs(occ_obstacle.velocity().y()) >= 2.0) ? occ_obstacle.velocity().y() : 0.0;
      const auto& acceleration = occ_obstacle.acceleration();

      for (auto occ_point : occ_obstacle.points()) {
        // 使用速度和加速度计算预测位置，用于碰撞检测
        double predicted_x = occ_point.x() +
                             velocity_x * relative_time_ +
                             0.5 * acceleration.x() * relative_time_ * relative_time_;
        double predicted_y = occ_point.y() +
                             velocity_y * relative_time_ +
                             0.5 * acceleration.y() * relative_time_ * relative_time_;

        if (occ_point.x() < config_.occ_point_x_threshold() ||
            std::fabs(occ_point.y()) > config_.occ_point_y_threshold()) {
          // AINFO << "CheckOccPlanningTrajectory: ignore occ points, x: " << occ_point.x()
          //       << " , y: " << occ_point.y();
          continue;
        }

        const double distance =
            sqrt((last_occ_x_ - predicted_x) * (last_occ_x_ - predicted_x) +
                (last_occ_y_ - predicted_y) * (last_occ_y_ - predicted_y));
        if (distance < 0.3) {
          // AINFO << "CheckOccPlanningTrajectory occ points too near. ";
          continue;
        }

        last_occ_x_ = predicted_x;
        last_occ_y_ = predicted_y;

        const double obstacle_length = 0.2;
        const double obstacle_width = 0.2;
        const double obstacle_theta = 0.0;
        double predicted_x_test = predicted_x;
        if (config_.kocc_relative_time() >= 5.0){
          predicted_x_test = predicted_x - 10.0;
        }
        auto obstacle_box =
            pnc::Box2d(predicted_x_test, predicted_y, obstacle_theta,
                      obstacle_length, obstacle_width);

        if (vehicle_box.IsOverlap(obstacle_box)) {
          AINFO << "CheckOccPlanningTrajectory vehicle_box overlap obstacle_box. ";
          AINFO << "CheckOccPlanningTrajectory: relative_time=" << relative_time_
                 << ", occ_id=" << occ_obstacle.id()
                 << ", vehicle_center, x=" << vehicle_center_x
                 << ", y=" << vehicle_center_y
                 << ", predicted, x=" << predicted_x_test
                 << ", y=" << predicted_y
                 << " , occ points, x: " << occ_point.x()
                 << " , y: " << occ_point.y()
                 << " , velocity, x: " << velocity_x
                 << " , y: " << occ_obstacle.velocity().y()
                 << " , acceleration, x: " << acceleration.x()
                 << " , y: " << acceleration.y();
          is_overlap_occ_ = true;
          debug->set_occ_x(predicted_x_test);
          debug->set_occ_y(predicted_y);

          break;
        }
      }
    }

    if (is_overlap_occ_) {
      break;
    }

  }  // trajectory_point

  if (is_overlap_occ_) {
    is_overlap_occ_timer_++;
    AINFO << "CheckOccPlanningTrajectory is_overlap_occ_timer: " << is_overlap_occ_timer_;
  } else {
    is_overlap_occ_timer_ = 0;
  }

  debug->set_is_overlap_occ(is_overlap_occ_);
  debug->set_is_overlap_occ_timer(is_overlap_occ_timer_);
  bool active_occ = KeepActiveWithHold(
      is_overlap_occ_timer_ > config_.is_overlap_occ_timer(), &active_occ_start_time_ms_);
  if (active_occ) {
    AWARN << "CheckOccPlanningTrajectory planned trajectory overlap with occ.";
    safety->set_risk_type(pnc::SafetyOutput::OCC_TRAJECTORY_OVERLAP_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
  }

  const double task_end_time = pnc::Time::NowInMilliSeconds();
  ADEBUG << "CheckOccPlanningTrajectory cost time: "
         << task_end_time - task_start_time;

  return true;
}

bool SafetyMonitor::CheckInsufficientBrakingCapacity( pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_insufficient_braking()) {
    AINFO << "skip CheckInsufficientBrakingCapacity by config. ";
    return true;
  }

  auto debug = safety->mutable_safety_monitor_debug();
  if (is_first_hit_) {
    vehicle_mass_estimated_flg_ = true;
    is_first_hit_ = false;
  }

  if (vehicle_mass_estimated_flg_) {
    vehicle_mass_estimated_timer_++;
  }

  debug->set_vehicle_mass_estimated_timer(vehicle_mass_estimated_timer_);

  if (vehicle_mass_estimated_timer_ * 1 / FLAGS_safety_monitor_loop_rate <
      config_.vehicle_mass_estimated_skip_timer()) {
    return true;
  } else {
    vehicle_mass_estimated_flg_ = false;
    // vehicle_mass_estimated_timer_ = 0;
  }

  if (!local_view_.control_command->has_header()) {
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_CONTROL_CMD_ERROR);
    AERROR << "CheckInsufficientBrakingCapacity not received control command.";
    return true;
  }

  double control_mass =
      pnc::Clamp(local_view_.control_command->vehicle_mass(), 11000.0, 50000.0);

  // control_mass = 500000;

  // double ebs_mass = FLAGS_ebs_mass_for_test;
  double ebs_mass =
      local_view_.chassis_info->vehicle_body_info().vehicle_mass_kg();

  AINFO << "CheckInsufficientBrakingCapacity: control vehicle mass : " << control_mass
        << "ebs vehicle mass : " << ebs_mass;

  if (control_mass - ebs_mass > config_.vehicle_mass_diff_threshold()) {
    insufficient_braking_timer_++;
    AINFO << "CheckInsufficientBrakingCapacity_insufficient_braking_timer: " << insufficient_braking_timer_;

  } else {
    insufficient_braking_timer_ = 0;
  }

  debug->set_insufficient_braking_timer(insufficient_braking_timer_);

  bool is_braking_flg = false;
  if (insufficient_braking_timer_ * 1 / FLAGS_safety_monitor_loop_rate >
      config_.insufficient_braking_skip_timer()) {
    AWARN << "CheckInsufficientBrakingCapacity insufficient braking capacity.";
    is_braking_flg = true;
  }

  bool active_braking = KeepActiveWithHold(is_braking_flg, &active_braking_start_time_ms_);

  if (active_braking) {
    safety->set_risk_type(pnc::SafetyOutput::INSUFFICIENT_BRAKING_CAPACITY);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
  }

  return true;
}

bool SafetyMonitor::CheckPlanningPlannerSway(pnc::SafetyOutput* const safety) {
  auto debug = safety->mutable_safety_monitor_debug();
  debug->set_is_sway(false);
  debug->set_is_sway_warn(false);
  debug->set_is_sway_brake(false);
  debug->set_sway_count(0);
  debug->set_sway_state(0);
  if (!config_.enable_check_planning_planner_sway()) {
    AINFO << "skip CheckPlanningPlannerSway by config.";
    return true;
  }

  // 获取方向盘角度及有效性
  if (!local_view_.chassis_info->has_steer_info()) {
    AERROR << "CheckPlanningPlannerSway no steer_info in chassis_info";
    return true;
  }
  const auto& steer_info = local_view_.chassis_info->steer_info();
  if (!steer_info.steer_angle_isvalid()) {
    AINFO << "CheckPlanningPlannerSway steer angle invalid";
    return true;
  }

  double steer_angle = steer_info.steer_angle_actual() * (180.0 / 3.14159265358979323846);   // 单位：度，左正右负
  double lat_acc = 0.0;
  bool lat_acc_valid = false;
  if (local_view_.localization != nullptr &&
      local_view_.localization->has_header()) {
    lat_acc = local_view_.localization->linear_acceleration().y();
    lat_acc_valid = std::isfinite(lat_acc);
  }
  AINFO << "CheckPlanningPlannerSway steer angle: " << steer_angle
        << " lat_acc: " << lat_acc << " lat_acc_valid: " << lat_acc_valid;
  double now = pnc::Time::NowInSeconds();

  const double lat_acc_th = config_.kswaylataccth();
  const auto lat_acc_confirms_side = [&](double steer_deg) {
    if (lat_acc_th <= 0.0 || !lat_acc_valid) {
      return true;
    }
    if (std::fabs(lat_acc) < lat_acc_th) {
      return false;
    }
    return (steer_deg > 0.0) == (lat_acc > 0.0);
  };
  const bool left_exceed =
      steer_angle > config_.kswayangleth() && lat_acc_confirms_side(steer_angle);
  const bool right_exceed =
      steer_angle < -config_.kswayangleth() && lat_acc_confirms_side(steer_angle);

  // 清理超过总时间窗口的摆动事件
  auto it = sway_events_.begin();
  while (it != sway_events_.end()) {
    if (now - it->timestamp > config_.kswaytotalwindow()) {
      it = sway_events_.erase(it);
    } else {
      ++it;
    }
  }

  // 转角超阈且侧向加速度同侧超阈，才进入左右状态；弯道回正过冲（转角反号、Ay 仍同侧）不计对侧。
  if (left_exceed) {   // 左转超阈值
    if (current_sway_state_ == 2 &&   // 上一次是右转超阈值
        (now - last_right_exceed_time_) <= config_.kswaytimewindow()) {
      // 成对窗口内从右转超阈值变为左转超阈值，计为一次摆动
      AINFO << "CheckPlanningPlannerSway detected: right -> left, time diff: "
            << now - last_right_exceed_time_
            << " pair_window_sec=" << config_.kswaytimewindow();
      sway_events_.push_back({now});
      // 重置状态，记录当前左转状态
      current_sway_state_ = 1;
      last_left_exceed_time_ = now;
      last_right_exceed_time_ = 0.0;
    } else {
      // 正常更新左转状态
      if (current_sway_state_ != 1) {
        current_sway_state_ = 1;
        last_left_exceed_time_ = now;
      }
    }
  } else if (right_exceed) {  // 右转超阈值
    if (current_sway_state_ == 1 &&   // 上一次是左转超阈值
        (now - last_left_exceed_time_) <= config_.kswaytimewindow()) {
      // 成对窗口内从左转超阈值变为右转超阈值，计为一次摆动
      AINFO << "CheckPlanningPlannerSway detected: left -> right, time diff: "
            << now - last_left_exceed_time_
            << " pair_window_sec=" << config_.kswaytimewindow();
      sway_events_.push_back({now});
      current_sway_state_ = 2;
      last_right_exceed_time_ = now;
      last_left_exceed_time_ = 0.0;
    } else {
      if (current_sway_state_ != 2) {
        current_sway_state_ = 2;
        last_right_exceed_time_ = now;
      }
    }
  } else if (std::fabs(steer_angle) <= config_.kswayangleth()) {
    // 角度小于阈值，重置状态机
    if (now - last_left_exceed_time_ > config_.kswaytotalwindow() &&
    now - last_right_exceed_time_ > config_.kswaytotalwindow()) {
      current_sway_state_ = 0;
      last_left_exceed_time_ = 0.0;
      last_right_exceed_time_ = 0.0;
    }
  }
  const int warn_count = static_cast<int>(config_.kswayminswaycount()) > 0
                             ? static_cast<int>(config_.kswayminswaycount())
                             : 3;
  int brake_count = static_cast<int>(config_.kswaybrakecount()) > 0
                        ? static_cast<int>(config_.kswaybrakecount())
                        : 4;
  if (brake_count < warn_count) {
    brake_count = warn_count;
  }
  AINFO << "CheckPlanningPlannerSway current_sway_state_= " << current_sway_state_
        << " , last_left_exceed_time_= " << last_left_exceed_time_
        << " , last_right_exceed_time_= " << last_right_exceed_time_
        << " , now= " << now
        << " , rightswaytimewindow=" << now - last_right_exceed_time_
        << " , leftswaytimewindow=" << now - last_left_exceed_time_
        << " , sway_events_.size()= " << sway_events_.size()
        << " , warn_count=" << warn_count
        << " , brake_count=" << brake_count
        << " , lat_acc=" << lat_acc
        << " , lat_acc_th=" << lat_acc_th
        << " , left_exceed=" << left_exceed
        << " , right_exceed=" << right_exceed;
  const int sway_count = static_cast<int>(sway_events_.size());
  const bool is_sway_warn = sway_count >= warn_count;
  const bool is_sway_brake = sway_count >= brake_count;
  if (is_sway_brake) {
    AINFO << "CheckPlanningPlannerSway Planning trajectory causes vehicle sway, "
          << "count = " << sway_count << " level=2 IMMINENT_BRAKE";
    AWARN << "CheckPlanningPlannerSway PlanningPlannerSwayBrake.";
  } else if (is_sway_warn) {
    AINFO << "CheckPlanningPlannerSway Planning trajectory causes vehicle sway, "
          << "count = " << sway_count << " level=1 WARNING";
    AWARN << "CheckPlanningPlannerSway PlanningPlannerSwayError.";
  }

  bool active_sway =
      KeepActiveWithHold(is_sway_warn, &active_sway_start_time_ms_);
  bool active_sway_brake =
      KeepActiveWithHold(is_sway_brake, &active_sway_brake_start_time_ms_);
  if (active_sway_brake) {
    active_sway = true;
  }

  if (active_sway_brake) {
    safety->set_risk_type(pnc::SafetyOutput::PLANNING_PLANNER_SWAY_ERROR);
    safety->set_risk_level(pnc::SafetyOutput::IMMINENT_BRAKE);
  } else if (active_sway) {
    safety->set_risk_type(pnc::SafetyOutput::PLANNING_PLANNER_SWAY_ERROR);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
  }

  debug->set_is_sway(active_sway);
  debug->set_is_sway_warn(active_sway);
  debug->set_is_sway_brake(active_sway_brake);
  debug->set_sway_count(static_cast<uint32_t>(std::max(0, sway_count)));
  debug->set_sway_state(current_sway_state_);
  debug->set_sway_steer_angle_deg(steer_angle);
  return true;
}

bool SafetyMonitor::CheckPlanningPlannerCrosslane(pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_planning_planner_crosslane()) {
    AINFO << "skip CheckPlanningPlannerCrosslane by config.";
    return true;
  }
  // 跟车模式不判断
  if (FLAGS_enable_planner_crosslane_follow_mode &&
    local_view_.chassis_info && 
    local_view_.chassis_info->has_vehicle_body_info() &&
    local_view_.chassis_info->vehicle_body_info().ipts_function_mode_req() == 2) {
    AINFO << "CheckPlanningPlannerCrosslane leader_vehicle_mode is TRAJECTORY_FOLLOW";
    return true;
  }
  // 获取车道信息
  if (!local_view_.em_lanes) {
    AINFO << "CheckPlanningPlannerCrosslane em_lanes is null";
    return true;
  }
  const auto& em_lanes = *local_view_.em_lanes;
  if (em_lanes.lane_info_size() == 0) {
    AINFO << "CheckPlanningPlannerCrosslane no lane info";
    return true;
  }

  // 自车宽度（一半）
  int current_lane_idx = -1;
  const auto& truck_config = pnc::TruckConfigProvider::GetConfig();
  double half_width = truck_config.tractor_config().width() / 2.0;

  for (int i = 0; i < em_lanes.lane_info_size(); ++i) {
    const auto& li = em_lanes.lane_info(i);
    if (li.has_curve_center()) {
      float c0_center =
          li.curve_center().c0();  // Lateral offset from lane centerline
      float half_lane = li.width() * 0.5f;
      if (fabs(c0_center) <= (half_lane + half_width)) {
        current_lane_idx = i;
        break;
      }
    }
  }

  if (current_lane_idx == -1) {
    AINFO << "CheckPlanningPlannerCrosslane no matching lane found";
    return true;
  }

  const auto& ego_lane = em_lanes.lane_info(current_lane_idx);

  if (!ego_lane.has_leftline_id() || !ego_lane.has_rightline_id()) {
    AINFO << "CheckPlanningPlannerCrosslane no left/right line id";
    return true;
  }

  // 提取车道线多项式系数
  struct LaneLineData {
    float c0 = 0.0f;
    float c1 = 0.0f;
    float c2 = 0.0f;
    float c3 = 0.0f;
    bool valid = false;
  };

  auto get_lane_line_data = [&](int32_t target_id) -> LaneLineData {
    LaneLineData data;
    for (const auto& mark : em_lanes.lane_mark()) {
      if (mark.id() == target_id && mark.has_curve_vehicle_coord()) {
        const auto& curve = mark.curve_vehicle_coord();
        data.c0 = curve.c0();
        data.c1 = curve.c1();
        data.c2 = curve.c2();
        data.c3 = curve.c3();
        // 有效性检查：多项式系数不全为零，且 c0 在合理范围内
        bool all_zero = (data.c0 == 0.0f && data.c1 == 0.0f &&
                         data.c2 == 0.0f && data.c3 == 0.0f);
        data.valid = !all_zero && std::fabs(data.c0) < 5.0f;
        break;
      }
    }
    return data;
  };

  LaneLineData left_line = get_lane_line_data(ego_lane.leftline_id());
  if (!left_line.valid) {
    AINFO << "CheckPlanningPlannerCrosslane: left line invalid"
          << " , c0: " << left_line.c0 << " , c1: " << left_line.c1
          << " , c2: " << left_line.c2 << " , c3: " << left_line.c3;
  }

  LaneLineData right_line = get_lane_line_data(ego_lane.rightline_id());
  if (!right_line.valid) {
    AINFO << "CheckPlanningPlannerCrosslane: right line invalid"
          << " , c0: " << right_line.c0 << " , c1: " << right_line.c1
          << " , c2: " << right_line.c2 << " , c3: " << right_line.c3;
  }

  if (!left_line.valid && !right_line.valid) {
    AINFO << "CheckPlanningPlannerCrosslane all line curve invalid";
    return true;
  }

  // 车辆坐标系：x向前，y向左为正。自车后轴中心在(0,0)，左边缘 y = +half_width，右边缘 y = -half_width
  // 压线条件：左边缘 >= 左车道线 c0 或 右边缘 <= 右车道线 c0
  bool is_crossing = (left_line.valid && half_width >= left_line.c0) ||
                     (right_line.valid && -half_width <= right_line.c0);
  if (is_crossing) {
    if (left_line.valid) {
      AINFO << "CheckPlanningPlannerCrosslane: is_crossing: " << is_crossing
             << " , half_width: " << half_width
             << " , left_c0: " << left_line.c0;
    }
    if (right_line.valid) {
      AINFO << "CheckPlanningPlannerCrosslane: is_crossing: " << is_crossing
             << " , half_width: " << half_width
             << " , right_c0: " << right_line.c0;
    }
  }
  double now = pnc::Time::NowInSeconds();
  const double frame_interval = 1.0 / FLAGS_safety_monitor_loop_rate;  // 10 Hz
  const int continuous_threshold = static_cast<int>(config_.kcrosslane_continuous() / frame_interval); // 连续2秒帧数

  // 连续压线计数器（成员变量）
  if (is_crossing) {
    cross_lane_continuous_counter_++;
  } else {
    cross_lane_continuous_counter_ = 0;
  }

  // 滑动窗口记录压线时刻（成员变量 cross_lane_history_ 为 std::vector<double>）
  if (is_crossing) {
    cross_lane_history_.push_back(now);
  }
  // 清理过期记录
  auto it = cross_lane_history_.begin();
  while (it != cross_lane_history_.end()) {
    if (now - *it > config_.kcrosslane_window_du()) {
      it = cross_lane_history_.erase(it);
    } else {
      ++it;
    }
  }

  // 窗口内压线总时长（帧数 * 帧间隔）
  double total_crossing_duration = double(cross_lane_history_.size()) * frame_interval;

  bool should_alert = false;
  if (cross_lane_continuous_counter_ > continuous_threshold) {
    AWARN << "CheckPlanningPlannerCrosslane_PlanningPlannerCrosslaneError_Typ1.";
    should_alert = true;
  } else if (total_crossing_duration > config_.kcrosslane_du_thresh()) {
    AWARN << "CheckPlanningPlannerCrosslane_PlanningPlannerCrosslaneError_Typ2.";
    should_alert = true;
  }

  bool active_crosslane = KeepActiveWithHold(should_alert, &active_crosslane_start_time_ms_);

  if (active_crosslane) {
    safety->set_risk_type(pnc::SafetyOutput::PLANNING_PLANNER_CROSSLANE_ERROR);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
  }

  // 可选调试信息
  auto debug = safety->mutable_safety_monitor_debug();
  debug->set_cross_lane_continuous_counter(cross_lane_continuous_counter_);
  debug->set_total_crossing_duration_in_window(total_crossing_duration);
  debug->set_is_crosslane(active_crosslane);

  return true;
}

bool SafetyMonitor::CheckSlipperyRoadCondition( pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_slippery_road()) {
    AINFO << "skip CheckSlipperyRoadCondition by config. ";
    return true;
  }

  if (!local_view_.chassis_info->vehicle_body_info().has_header()) {
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_VEHICLE_BODY_ERROR);
    AERROR << "CheckSlipperyRoadCondition not received wiper status.";
    return true;
  }

  auto debug = safety->mutable_safety_monitor_debug();

  // 1. vehicle status
  bool wiper_valid =
      local_view_.chassis_info->vehicle_body_info().wiper_valid();
  auto wiper_status = local_view_.chassis_info->vehicle_body_info().wiper();

  AINFO << "CheckSlipperyRoadCondition: wiper_valid : " << wiper_valid
        << " , wiper_status: " << wiper_status
        << " , high_speed_wiper_timer: " << high_speed_wiper_timer_;

  if (wiper_valid && wiper_status == uint(6)) {
    high_speed_wiper_timer_++;
  } else {
    high_speed_wiper_timer_ = 0;
  }

  debug->set_high_speed_wiper_timer(high_speed_wiper_timer_);

  bool is_slippery_flg = false;
  if (high_speed_wiper_timer_ * 1 / FLAGS_safety_monitor_loop_rate >
      config_.high_speed_wiper_timer()) {
    AWARN << "CheckSlipperyRoadCondition slip road by wiper.";
    is_slippery_flg = true;
  }

  // 2. vehicle slip rate
  const bool front_left_valid =
      local_view_.chassis_info->wheel_speed_info().front_left_valid();
  const bool front_right_valid =
      local_view_.chassis_info->wheel_speed_info().front_right_valid();
  const bool rear_right_valid =
      local_view_.chassis_info->wheel_speed_info().rear_right_valid();
  const bool rear_left_valid =
      local_view_.chassis_info->wheel_speed_info().rear_left_valid();

  const double front_left_speed =
      local_view_.chassis_info->wheel_speed_info().front_left_speed();
  const double front_right_speed =
      local_view_.chassis_info->wheel_speed_info().front_right_speed();
  const double rear_left_speed =
      local_view_.chassis_info->wheel_speed_info().rear_left_speed();
  const double rear_right_speed =
      local_view_.chassis_info->wheel_speed_info().rear_right_speed();

  double vehicle_speed = pnc::TruckStateProvider::speed() * 3.6;

  if (vehicle_speed < config_.slip_rate_speed_threshold()) {
    AINFO << "CheckSlipperyRoadCondition disable slip rate cal because of low vehicle speed. ";
    return true;
  }

  // brake state
  double front_left_slip_rate =
      (vehicle_speed - front_left_speed) / (std::max(vehicle_speed, 0.001));

  double front_right_slip_rate =
      (vehicle_speed - front_right_speed) / (std::max(vehicle_speed, 0.001));

  double rear_left_slip_rate =
      (vehicle_speed - rear_left_speed) / (std::max(vehicle_speed, 0.001));

  double rear_right_slip_rate =
      (vehicle_speed - rear_right_speed) / (std::max(vehicle_speed, 0.001));

  debug->set_front_left_slip_rate(front_left_slip_rate);
  debug->set_front_right_slip_rate(front_right_slip_rate);
  debug->set_rear_left_slip_rate(rear_left_slip_rate);
  debug->set_rear_right_slip_rate(rear_right_slip_rate);

  // front left
  if (front_left_slip_rate > config_.front_left_slip_rate_threshold() &&
      front_left_valid) {
    front_left_slip_rate_timer_++;
  } else {
    front_left_slip_rate_timer_ = 0;
  }
  debug->set_front_left_slip_rate_timer(front_left_slip_rate_timer_);
  if (front_left_slip_rate_timer_ >
      config_.front_left_slip_rate_timer_threshold()) {
    AWARN << "CheckSlipperyRoadCondition slip road by slip rate.";
    is_slippery_flg = true;
  }

  // front right
  if (front_right_slip_rate > config_.front_right_slip_rate_threshold() &&
      front_right_valid) {
    front_right_slip_rate_timer_++;
  } else {
    front_right_slip_rate_timer_ = 0;
  }
  debug->set_front_right_slip_rate_timer(front_right_slip_rate_timer_);

  if (front_right_slip_rate_timer_ >
      config_.front_right_slip_rate_timer_threshold()) {
    AWARN << "CheckSlipperyRoadCondition slip road by slip rate.";
    is_slippery_flg = true;
  }

  // rear left
  if (rear_left_slip_rate > config_.rear_left_slip_rate_threshold() &&
      rear_left_valid) {
    rear_left_slip_rate_timer_++;
  } else {
    rear_left_slip_rate_timer_ = 0;
  }
  debug->set_rear_left_slip_rate_timer(rear_left_slip_rate_timer_);

  if (rear_left_slip_rate_timer_ >
      config_.rear_left_slip_rate_timer_threshold()) {
    AWARN << "CheckSlipperyRoadCondition slip road by slip rate.";
    // safety->set_risk_type(pnc::SafetyOutput::SLIPPERY_ROAD_RISK);
    // safety->set_risk_level(pnc::SafetyOutput::WARNING);
    // return true;
  }

  // rear right
  if (rear_right_slip_rate > config_.rear_right_slip_rate_threshold() &&
      rear_right_valid) {
    rear_right_slip_rate_timer_++;
  } else {
    rear_right_slip_rate_timer_ = 0;
  }
  debug->set_rear_right_slip_rate_timer(rear_right_slip_rate_timer_);

  if (rear_right_slip_rate_timer_ >
      config_.rear_right_slip_rate_timer_threshold()) {
    AWARN << "CheckSlipperyRoadCondition slip road by slip rate.";
    // safety->set_risk_type(pnc::SafetyOutput::SLIPPERY_ROAD_RISK);
    // safety->set_risk_level(pnc::SafetyOutput::WARNING);
    // return true;
  }

  bool active_slippery = KeepActiveWithHold(is_slippery_flg, &active_slippery_start_time_ms_);

  if (active_slippery) {
    safety->set_risk_type(pnc::SafetyOutput::SLIPPERY_ROAD_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
  }

  return true;
}

bool SafetyMonitor::CheckVehicleRolloverCondition( pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_vehicle_rollover()) {
    AINFO << "skip CheckVehicleRolloverCondition by config. ";
    return true;
  }

  if (!local_view_.localization->has_header()) {
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_LOCALIZATION_ERROR);
    AERROR << "CheckVehicleRolloverCondition not received localization.";
    return true;
  }
  auto debug = safety->mutable_safety_monitor_debug();

  double vehicle_speed = local_view_.localization->linear_velocity().x();
  double vehicle_yaw_rate = local_view_.localization->angular_velocity().z();

  double vehicle_lat_acceleration =
      local_view_.localization->linear_acceleration().y();

  AINFO << "CheckVehicleRolloverCondition: vehicle_lat_acceleration_loc : " << vehicle_lat_acceleration
        << ", vehicle_lat_acceleration_cal: " << vehicle_speed * vehicle_yaw_rate;

  debug->set_cal_vehicle_lat_acceleration(vehicle_speed * vehicle_yaw_rate);

  double center_of_mass_height = 1.878;  // 1878(空载)/2080(满载)

  // lateral load transfer ratio
  double ltr =
      2.0 * vehicle_lat_acceleration * center_of_mass_height / (1.97 * 9.8);

  debug->set_ltr(ltr);

  if (std::fabs(ltr) > config_.vehicle_ltr_threshold()) {
    vehicle_rollover_timer_++;
  } else {
    vehicle_rollover_timer_ = 0;
  }
  AINFO << "CheckVehicleRolloverCondition: LTR: " << ltr
        << ", vehicle_rollover_timer: " << vehicle_rollover_timer_;
  debug->set_vehicle_rollover_timer(vehicle_rollover_timer_);

  bool is_rollover_flg = false;
  if (vehicle_rollover_timer_ * 1 / FLAGS_safety_monitor_loop_rate >
          config_.vehicle_rollover_timer() ||
      FLAGS_vehicle_rollover_test) {
    AWARN << "CheckVehicleRolloverCondition vehicle rollover risk";
    is_rollover_flg = true;
  }

  bool active_rollover = KeepActiveWithHold(is_rollover_flg, &active_rollover_start_time_ms_);

  if (active_rollover) {
    safety->set_risk_type(pnc::SafetyOutput::VEHICLE_ROLLOVER_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
  }

  return true;
}

bool SafetyMonitor::CheckVehicleDriftingCondition( pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_vehicle_drifting()) {
    AINFO << "skip CheckVehicleDriftingCondition by config. ";
    return true;
  }

  auto debug = safety->mutable_safety_monitor_debug();

  if (!local_view_.localization || !local_view_.localization->has_header()) {
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_LOCALIZATION_ERROR);
    AERROR << "CheckVehicleDriftingCondition not received localization.";
    return true;
  }

  const double vehicle_speed = local_view_.localization->linear_velocity().x();
  const double speed_kph = vehicle_speed * 3.6;
  const double ay = local_view_.localization->linear_acceleration().y();
  const double yaw_rate = local_view_.localization->angular_velocity().z();
  const double ay_cal = vehicle_speed * yaw_rate;

  double steer = 0.0;
  double steer_rate_dps = 0.0;
  bool steer_valid = false;
  bool steer_rate_valid = false;
  if (local_view_.chassis_info && local_view_.chassis_info->has_steer_info()) {
    const auto& steer_info = local_view_.chassis_info->steer_info();
    steer_valid = steer_info.steer_angle_isvalid();
    steer = steer_info.steer_angle_actual();
    steer_rate_valid = steer_info.steer_angle_speed_isvalid();
    steer_rate_dps = steer_info.steer_angle_speed();
  }
  const double front_delta = steer / 1423.9 * (steer_valid ? 1.0 : 0.0);
  constexpr double kv = 0.04;
  const double yaw_rate_reference =
      vehicle_speed * front_delta /
      (wheel_base_tractor_ * (1.0 + kv * vehicle_speed * vehicle_speed));
  const double yaw_rate_error = yaw_rate - yaw_rate_reference;
  const double abs_err = std::fabs(yaw_rate_error);

  const bool speed_ok = speed_kph > config_.drifting_speed_threshold();
  const double abs_ay = std::fabs(ay);
  const double lat_accel_gate = config_.drifting_lat_accel_gate();
  const bool ay_ok = abs_ay > lat_accel_gate;
  const double max_steer_rate_dps = config_.drifting_max_steer_rate();
  const bool steer_rate_ok =
      !steer_rate_valid || std::fabs(steer_rate_dps) <= max_steer_rate_dps;
  const bool abs_err_ok = abs_err > config_.drifting_yaw_rate_threshold();
  const bool same_sign = yaw_rate * yaw_rate_reference >= 0.0;
  const bool understeer =
      same_sign && std::fabs(yaw_rate) + 1.0e-6 < std::fabs(yaw_rate_reference);
  const bool yaw_err_ok = abs_err_ok && !understeer;
  const bool raw_hit = speed_ok && ay_ok && steer_rate_ok && yaw_err_ok;
  // Require the full gate every frame. Do not keep counting after speed drops.
  if (raw_hit) {
    vehicle_drifting_timer_++;
  } else {
    vehicle_drifting_timer_ = 0;
  }

  debug->set_yaw_rate_reference(yaw_rate_reference);
  debug->set_vehicle_drifting_timer(vehicle_drifting_timer_);

  AINFO << "CheckVehicleDriftingCondition:"
        << " speed_ok=" << speed_ok << " ay_ok=" << ay_ok
        << " steer_rate_ok=" << steer_rate_ok << " abs_err_ok=" << abs_err_ok
        << " understeer=" << understeer << " yaw_err_ok=" << yaw_err_ok
        << " spd_kph=" << speed_kph << " Ay=" << ay << " Ay_cal=" << ay_cal
        << " yaw=" << yaw_rate << " yaw_ref=" << yaw_rate_reference
        << " yaw_err=" << yaw_rate_error << " abs_err=" << abs_err
        << " steer=" << steer << " steer_spd=" << steer_rate_dps
        << " timer=" << vehicle_drifting_timer_;

  bool is_drifting_flg = false;
  if (vehicle_drifting_timer_ * 1.0 / FLAGS_safety_monitor_loop_rate >=
          config_.drifting_timer() ||
      FLAGS_vehicle_drifting_test) {
    AWARN << "CheckVehicleDriftingCondition vehicle drifting risk";
    is_drifting_flg = true;
  }

  bool active_drifting =
      KeepActiveWithHold(is_drifting_flg, &active_drifting_start_time_ms_);
  if (active_drifting) {
    safety->set_risk_type(pnc::SafetyOutput::VEHICLE_DRIFTING_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
  }

  return true;
}

bool SafetyMonitor::CheckVehicleHardSteeringCondition(
    pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_vehicle_hard_steering()) {
    AINFO << "skip CheckVehicleHardSteeringCondition by config. ";
    vehicle_hard_steering_timer_ = 0;
    return true;
  }

  auto debug = safety->mutable_safety_monitor_debug();

  if (!local_view_.localization || !local_view_.localization->has_header()) {
    vehicle_hard_steering_timer_ = 0;
    AINFO << "CheckVehicleHardSteeringCondition skip: no localization.";
    return true;
  }
  if (!local_view_.chassis_info ||
      !local_view_.chassis_info->has_steer_info()) {
    vehicle_hard_steering_timer_ = 0;
    AINFO << "CheckVehicleHardSteeringCondition skip: no steer_info.";
    return true;
  }

  const auto& steer_info = local_view_.chassis_info->steer_info();
  if (!steer_info.steer_angle_isvalid() ||
      !steer_info.steer_angle_speed_isvalid()) {
    vehicle_hard_steering_timer_ = 0;
    AINFO << "CheckVehicleHardSteeringCondition skip: invalid steer.";
    return true;
  }

  const double vehicle_speed = local_view_.localization->linear_velocity().x();
  const double speed_kph = vehicle_speed * 3.6;
  if (speed_kph < config_.hard_steering_speed_threshold()) {
    vehicle_hard_steering_timer_ = 0;
    return true;
  }

  // steer_angle_actual is rad; steer_angle_speed is treated as deg/s
  // (same as EAES / drifting monitor).
  const double steer_angle_deg =
      steer_info.steer_angle_actual() * kHardSteeringRadToDeg;
  const double steer_rate_dps = steer_info.steer_angle_speed();
  const double yaw_rate = local_view_.localization->angular_velocity().z();
  const double abs_speed =
      std::max(std::fabs(vehicle_speed), kKappaMinSpeedMps);
  const double abs_kappa = std::fabs(yaw_rate) / abs_speed;

  const auto& tractor = pnc::TruckConfigProvider::GetConfig().tractor_config();
  const double steer_ratio =
      tractor.steer_ratio() > 1.0 ? tractor.steer_ratio() : kDefaultSteerRatio;
  const double wheel_base = tractor.wheel_base() > 1.0
                                ? tractor.wheel_base()
                                : kDefaultWheelBaseM;
  const double max_steer_deg = tractor.max_steer_angle() > 0.0
                                   ? tractor.max_steer_angle()
                                   : kDefaultMaxSteerAngleDeg;
  const double max_rate_dps = tractor.max_steer_angle_rate() > 0.0
                                  ? tractor.max_steer_angle_rate()
                                  : kDefaultMaxSteerRateDps;

  const double rate_fallback =
      DefaultSteerRateLimitDps(speed_kph, max_rate_dps);
  const double angle_fallback = DefaultSteerAngleLimitDeg(
      abs_kappa, wheel_base, steer_ratio, max_steer_deg);
  const double rate_limit_dps = InterpolateLookup(
      config_.hard_steering_speed_steer_rate_limit_x(),
      config_.hard_steering_speed_steer_rate_limit_y(),
      static_cast<int>(config_.hard_steering_speed_steer_rate_limit_size()),
      speed_kph, rate_fallback);
  const double angle_limit_deg = InterpolateLookup(
      config_.hard_steering_kappa_steer_angle_limit_x(),
      config_.hard_steering_kappa_steer_angle_limit_y(),
      static_cast<int>(config_.hard_steering_kappa_steer_angle_limit_size()),
      abs_kappa, angle_fallback);

  const bool rate_exceeded = std::fabs(steer_rate_dps) > rate_limit_dps;
  const bool angle_exceeded = std::fabs(steer_angle_deg) > angle_limit_deg;
  const bool raw_hit = rate_exceeded && angle_exceeded;
  if (raw_hit) {
    vehicle_hard_steering_timer_++;
  } else {
    vehicle_hard_steering_timer_ = 0;
  }

  debug->set_hard_steering_steer_angle_deg(steer_angle_deg);
  debug->set_hard_steering_steer_rate_dps(steer_rate_dps);
  debug->set_hard_steering_kappa(abs_kappa);
  debug->set_hard_steering_steer_rate_limit_dps(rate_limit_dps);
  debug->set_hard_steering_steer_angle_limit_deg(angle_limit_deg);
  debug->set_hard_steering_rate_exceeded(rate_exceeded);
  debug->set_hard_steering_angle_exceeded(angle_exceeded);
  debug->set_vehicle_hard_steering_timer(vehicle_hard_steering_timer_);

  AINFO << "CheckVehicleHardSteeringCondition:"
        << " spd_kph=" << speed_kph << " kappa=" << abs_kappa
        << " steer_deg=" << steer_angle_deg
        << " steer_rate_dps=" << steer_rate_dps
        << " rate_lim=" << rate_limit_dps << " angle_lim=" << angle_limit_deg
        << " rate_ex=" << rate_exceeded << " angle_ex=" << angle_exceeded
        << " timer=" << vehicle_hard_steering_timer_;

  bool is_hard_steering = false;
  if (vehicle_hard_steering_timer_ * 1.0 / FLAGS_safety_monitor_loop_rate >=
      config_.hard_steering_timer()) {
    AWARN << "CheckVehicleHardSteeringCondition vehicle hard steering risk";
    is_hard_steering = true;
  }

  const bool active_hard_steering = KeepActiveWithHold(
      is_hard_steering, &active_hard_steering_start_time_ms_);
  if (active_hard_steering) {
    safety->set_risk_type(pnc::SafetyOutput::VEHICLE_HARD_STEERING_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
  }

  return true;
}

bool SafetyMonitor::CheckInput() {
  if (!local_view_.prediction_obstacles->has_header()) {
    AERROR << "Input prediction_obstacles is not ready!";
    return false;
  }

  if (!local_view_.adc_trajectory->has_header()) {
    AERROR << "Input adc_trajectory is not ready!";
    return false;
  }

  bool is_input_ok = true;
  const double now = pnc::Time::NowInSeconds();

  if (std::fabs(now -
                local_view_.prediction_obstacles->header().timestamp_sec()) >
      FLAGS_safety_prediction_msg_delay_threshold) {
    AERROR << "Input prediction_obstacles is delay! delay time: "
           << now - local_view_.prediction_obstacles->header().timestamp_sec();
    // Alarm::Instance()->AddErrorType(ErrorType::kPredictionDelay);
    if (!FLAGS_safety_ignore_prediction_msg_delay) {
      is_input_ok = false;
    }
  }

  if (std::fabs(now - local_view_.adc_trajectory->header().timestamp_sec()) >
      FLAGS_safety_trajectory_msg_delay_threshold) {
    AERROR << "Input prediction_obstacles is delay! delay time: "
           << now - local_view_.prediction_obstacles->header().timestamp_sec();
    // Alarm::Instance()->AddErrorType(ErrorType::kPredictionDelay);
    if (!FLAGS_safety_ignore_trajectory_msg_delay) {
      is_input_ok = false;
    }
  }

  return is_input_ok;
}

bool SafetyMonitor::IsHNPStatusReady() {
  if (!local_view_.HNP_status->has_status()) {
    return false;
  }
  if (local_view_.HNP_status->status() == pnc::HNPStatus::HNP_OFF ||
      local_view_.HNP_status->status() == pnc::HNPStatus::HNP_REJECT ||
      local_view_.HNP_status->status() == pnc::HNPStatus::HNP_READY ||
      local_view_.HNP_status->status() == pnc::HNPStatus::HNP_FAILURE) {
    return false;
  }
  return true;
}

void SafetyMonitor::FillHeader(pnc::SafetyOutput* const safety) {
  double now_time = pnc::Time::NowInSeconds();
  auto* header = safety->mutable_header();
  header->set_module_name("safety_monitor");
  header->set_timestamp_sec(now_time);
  if (local_view_.adc_trajectory->has_header()) {
    safety->mutable_header()->set_lidar_timestamp(
        local_view_.adc_trajectory->header().lidar_timestamp());
    safety->mutable_header()->set_camera_timestamp(
        local_view_.adc_trajectory->header().camera_timestamp());
    safety->mutable_header()->set_radar_timestamp(
        local_view_.adc_trajectory->header().radar_timestamp());
  }
  header->set_sequence_num(sequence_num_);
  // header->set_frame_id("vehicle");
}

// ============================================================================
// 轨迹偏差监控（编队跟随模式）
// ============================================================================

bool SafetyMonitor::CheckTrajectoryDeviation(pnc::SafetyOutput* const safety) {
  // 前提条件1: 编队行驶模式下，跟随模式激活
  if (!local_view_.platoon_state) {
    AINFO << "CheckTrajectoryDeviation: platoon_state is null, skip.";
    return true;
  }
  
  const auto& platoon_state = *local_view_.platoon_state;
  // 跟随模式状态：FOLLOW_PLATOONING = 13
  if (platoon_state.state() != pnc::PlatoonState::FOLLOW_PLATOONING) {
    AINFO << "CheckTrajectoryDeviation: not in follow platooning mode (state=" 
          << platoon_state.state() << "), skip.";
    return true;
  }

  // 前提条件2: 车速在5kph～90kph范围（1.39m/s ~ 25m/s）
  double ego_speed = pnc::TruckStateProvider::speed();  // m/s
  const double kMinSpeed = 5.0 / 3.6;   // 5 kph -> m/s
  const double kMaxSpeed = 90.0 / 3.6;  // 90 kph -> m/s
  
  if (ego_speed < kMinSpeed || ego_speed > kMaxSpeed) {
    AINFO << "CheckTrajectoryDeviation: speed out of range (" << ego_speed 
          << " m/s), skip.";
    return true;
  }

  if (!FLAGS_trajectory_deviat_dis_exempt_debug_mode) {
    // 前提条件3: 打转向灯时不检查（避免变道误报）
    if (local_view_.chassis_info) {
      bool left_turn = local_view_.chassis_info->vehicle_body_info().left_turn_signal();
      bool right_turn = local_view_.chassis_info->vehicle_body_info().right_turn_signal();
      if (left_turn || right_turn) {
        AINFO << "CheckTrajectoryDeviation: turn signal active (Left=" << left_turn 
              << ", Right=" << right_turn << "), skip.";
        return true;
      }
    }

    // 前提条件3.1: 急加速/急减速工况豁免
    double ego_accel = 0.0;
    if (local_view_.localization) {
      ego_accel = local_view_.localization->linear_acceleration().x();
    }
    double accel_threshold = config_.trajectory_deviation_accel_exemption_threshold();
    if (std::abs(ego_accel) > accel_threshold) {
      AINFO << "CheckTrajectoryDeviation: high acceleration/deceleration detected "
            << "(accel=" << ego_accel << " m/s², threshold=" << accel_threshold << "), skip.";
      // 豁免时重置计数器，避免豁免结束后立即报警
      current_point_exceed_counter_ = 0;
      future_point_exceed_counter_ = 0;
      history_point_exceed_counter_ = 0;
      return true;
    }

    // 前提条件3.2: 方向盘转角过大或转角速度过大豁免
    if (local_view_.chassis_info && local_view_.chassis_info->has_steer_info()) {
      const auto& steer_info = local_view_.chassis_info->steer_info();
      
      // 方向盘转角速度豁免
      if (steer_info.steer_angle_speed_isvalid()) {
        double steer_angle_speed = steer_info.steer_angle_speed();
        double steer_speed_threshold = config_.trajectory_deviation_steering_angle_speed_exemption_threshold();
        if (std::abs(steer_angle_speed) > steer_speed_threshold) {
          AINFO << "CheckTrajectoryDeviation: high steering angle speed detected "
                << "(speed=" << steer_angle_speed << " deg/s, threshold=" << steer_speed_threshold << "), skip.";
          current_point_exceed_counter_ = 0;
          future_point_exceed_counter_ = 0;
          history_point_exceed_counter_ = 0;
          return true;
        }
      }

      // 方向盘转角过大豁免
      if (steer_info.steer_angle_isvalid()) {
        double steer_angle = steer_info.steer_angle_actual() * (180.0 / M_PI);  // 弧度转度
        double steer_angle_threshold = config_.trajectory_deviation_steering_angle_exemption_threshold();
        if (std::abs(steer_angle) > steer_angle_threshold) {
          AINFO << "CheckTrajectoryDeviation: large steering angle detected "
                << "(angle=" << steer_angle << " deg, threshold=" << steer_angle_threshold << "), skip.";
          current_point_exceed_counter_ = 0;
          future_point_exceed_counter_ = 0;
          history_point_exceed_counter_ = 0;
          return true;
        }
      }
    }
  }

  // 前提条件4: 规划轨迹有效
  if (!local_view_.adc_trajectory || 
      local_view_.adc_trajectory->trajectory_point().empty()) {
    AINFO << "CheckTrajectoryDeviation: adc_trajectory is null or empty, skip.";
    return true;
  }

  // 前提条件5: 定位有效
  if (!local_view_.localization) {
    AINFO << "CheckTrajectoryDeviation: localization is null, skip.";
    return true;
  }

  // 更新历史轨迹缓存
  double current_time = pnc::Time::NowInSeconds();
  TrajectorySnapshot current_snapshot;
  current_snapshot.timestamp = current_time;
  const auto& traj_points = local_view_.adc_trajectory->trajectory_point();
  current_snapshot.trajectory.assign(traj_points.begin(), traj_points.end());
  
  // 存储轨迹规划时的局部坐标系原点（用于历史偏差检查的坐标转换）
  if (local_view_.adc_trajectory->has_localize_pose()) {
    const auto& traj_origin = local_view_.adc_trajectory->localize_pose();
    current_snapshot.ego_pose.set_x(traj_origin.x());
    current_snapshot.ego_pose.set_y(traj_origin.y());
    current_snapshot.ego_pose.set_theta(traj_origin.theta());
  }
  
  trajectory_history_.push_back(current_snapshot);
  
  // 清理过期快照（保留最近5秒）
  while (!trajectory_history_.empty() && 
         current_time - trajectory_history_.front().timestamp > 5.0) {
    trajectory_history_.pop_front();
  }

  AINFO << "CheckTrajectoryDeviation: speed=" << ego_speed << " m/s, "
        << "platoon_state=" << platoon_state.state() << ", "
        << "history_size=" << trajectory_history_.size();

  // 执行三个检查点
  bool current_deviation = CheckCurrentPointDeviation(safety);
  bool future_deviation = CheckFuturePointDeviation(safety);
  bool history_deviation = CheckHistoryPointDeviation(safety);

  // 综合判断是否存在偏差
  bool is_deviation = current_deviation || future_deviation || history_deviation;
  
  // 使用防抖保持机制：报警后最少持续 2s
  bool active_deviation = KeepActiveWithHold(is_deviation, &active_deviation_start_time_ms_);

  if (active_deviation) {
    safety->set_risk_type(pnc::SafetyOutput::TRAJECTORY_DEVIATE_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
    AWARN << "CheckTrajectoryDeviation: trajectory deviation detected! "
          << "current=" << current_deviation 
          << ", future=" << future_deviation 
          << ", history=" << history_deviation
          << ", active=" << active_deviation;
  }
  return true;
}

// 辅助函数：将全局坐标点转换到轨迹局部坐标系
// traj_origin: 轨迹规划时的车辆位姿（全局坐标系下的局部坐标系原点）
void GlobalToLocalTrajectory(double global_x, double global_y, double global_theta,
                             const pnc::LocalizePose& traj_origin,
                             double* local_x, double* local_y, double* local_theta) {
  double dx = global_x - traj_origin.x;
  double dy = global_y - traj_origin.y;
  double cos_h = std::cos(traj_origin.heading);
  double sin_h = std::sin(traj_origin.heading);
  
  // 旋转变换：全局坐标系 -> 轨迹局部坐标系
  *local_x = dx * cos_h + dy * sin_h;
  *local_y = -dx * sin_h + dy * cos_h;
  *local_theta = pnc::NormalizeAngle(global_theta - traj_origin.heading);
}

// 辅助函数：计算两点间欧氏距离
inline double ComputeDistance(double x1, double y1, double x2, double y2) {
  double dx = x2 - x1;
  double dy = y2 - y1;
  return std::sqrt(dx * dx + dy * dy);
}

// 辅助函数：角度差归一化到[-PI, PI]
inline double NormalizeAngle(double angle) {
  while (angle > M_PI) angle -= 2.0 * M_PI;
  while (angle < -M_PI) angle += 2.0 * M_PI;
  return angle;
}

// 1. 当前点偏差检查：基于"空间投影"的最近邻匹配
// 使用最近的历史规划轨迹（~0.5s前）与当前实际位置对比
bool SafetyMonitor::CheckCurrentPointDeviation(pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_trajectory_deviation()) {
    AINFO << "CheckCurrentPointDeviation: disabled by config.";
    return false;
  }

  // 获取当前车辆实际位置（全局坐标）
  const auto& loc = *local_view_.localization;
  double ego_global_x = loc.position().x();
  double ego_global_y = loc.position().y();
  double ego_global_heading = loc.heading();

  double current_time = pnc::Time::NowInSeconds();
  
  // 使用0.4~0.6s前的历史快照
  const TrajectorySnapshot* target_snapshot = nullptr;
  double min_time_diff = std::numeric_limits<double>::max();
  
  for (const auto& snapshot : trajectory_history_) {
    double time_diff = current_time - snapshot.timestamp;
    // 选择0.4~0.6s前的历史快照（约0.5s）
    if (time_diff >= 0.4 && time_diff <= 0.6 && time_diff < min_time_diff) {
      min_time_diff = time_diff;
      target_snapshot = &snapshot;
    }
  }
  
  if (!target_snapshot) {
    AINFO << "CheckCurrentPointDeviation: no recent historical snapshot, using current frame.";
    // 降级：如果找不到历史快照，使用当前规划
    if (local_view_.adc_trajectory->trajectory_point().empty()) return false;
    
    pnc::LocalizePose traj_origin;
    if (local_view_.adc_trajectory->has_localize_pose()) {
      const auto& proto_origin = local_view_.adc_trajectory->localize_pose();
      traj_origin.x = proto_origin.x();
      traj_origin.y = proto_origin.y();
      traj_origin.heading = proto_origin.theta();
    } else {
      return false;
    }
    
    double ego_local_x, ego_local_y, ego_local_heading;
    GlobalToLocalTrajectory(ego_global_x, ego_global_y, ego_global_heading,
                            traj_origin, &ego_local_x, &ego_local_y, &ego_local_heading);
    
    const auto& trajectory = local_view_.adc_trajectory->trajectory_point();
    // 遍历整条规划轨迹，找到距离P_ego欧氏距离最近的轨迹点P_ref
    double min_distance = std::numeric_limits<double>::max();
    int nearest_idx = -1;
    for (int i = 0; i < trajectory.size(); ++i) {
      const auto& point = trajectory[i];
      double dist = ComputeDistance(ego_local_x, ego_local_y, 
                                    point.path_point().x(), 
                                    point.path_point().y());
      if (dist < min_distance) {
        min_distance = dist;
        nearest_idx = i;
      }
    }
    if (nearest_idx < 0) return false;
    
    const auto& ref_point = trajectory[nearest_idx];
    double ref_x = ref_point.path_point().x();
    double ref_y = ref_point.path_point().y();
    double ref_theta = ref_point.path_point().theta();
    
    double dx = ego_local_x - ref_x;
    double dy = ego_local_y - ref_y;
    double lon_error = dx * std::cos(ref_theta) + dy * std::sin(ref_theta);
    double lat_error = -dx * std::sin(ref_theta) + dy * std::cos(ref_theta);
    double heading_error = NormalizeAngle(ego_local_heading - ref_theta);
    double heading_error_deg = heading_error * 180.0 / M_PI;
    
    AINFO << "CheckCurrentPointDeviation(fallback): nearest_idx=" << nearest_idx
          << ", lon_error=" << lon_error << " m"
          << ", lat_error=" << lat_error << " m"
          << ", heading_error=" << heading_error_deg << " deg";
          
    double lat_threshold = config_.trajectory_deviation_lat_threshold();
    double heading_threshold = config_.trajectory_deviation_heading_threshold();
    
    bool lat_exceeded = std::abs(lat_error) > lat_threshold;
    bool heading_exceeded = std::abs(heading_error_deg) > heading_threshold;
    
    if (lat_exceeded || heading_exceeded) {
      current_point_exceed_counter_++;
    } else {
      current_point_exceed_counter_ = 0;
    }
    
    bool is_deviation = current_point_exceed_counter_ >= config_.trajectory_deviation_current_frame_window();
    auto debug = safety->mutable_safety_monitor_debug();
    debug->set_trajectory_current_lat_error(lat_error);
    debug->set_trajectory_current_heading_error(heading_error_deg);
    debug->set_trajectory_current_deviation(is_deviation);
    return is_deviation;
  }

  // 使用历史快照中的规划轨迹
  const auto& trajectory = target_snapshot->trajectory;
  if (trajectory.empty()) return false;

  // 获取历史规划的原点
  pnc::LocalizePose traj_origin;
  traj_origin.x = target_snapshot->ego_pose.x();
  traj_origin.y = target_snapshot->ego_pose.y();
  traj_origin.heading = target_snapshot->ego_pose.theta();

  // 将车辆当前位置转换到历史轨迹的局部坐标系
  double ego_local_x, ego_local_y, ego_local_heading;
  GlobalToLocalTrajectory(ego_global_x, ego_global_y, ego_global_heading,
                          traj_origin, &ego_local_x, &ego_local_y, &ego_local_heading);

  // 遍历整条历史规划轨迹，找到距离P_ego欧氏距离最近的轨迹点P_ref
  double min_distance = std::numeric_limits<double>::max();
  int nearest_idx = -1;
  
  for (int i = 0; i < trajectory.size(); ++i) {
    const auto& point = trajectory[i];
    double dist = ComputeDistance(ego_local_x, ego_local_y, 
                                  point.path_point().x(), 
                                  point.path_point().y());
    if (dist < min_distance) {
      min_distance = dist;
      nearest_idx = i;
    }
  }

  if (nearest_idx < 0) return false;

  const auto& ref_point = trajectory[nearest_idx];
  double ref_x = ref_point.path_point().x();
  double ref_y = ref_point.path_point().y();
  double ref_theta = ref_point.path_point().theta();

  // 在P_ref处建立局部坐标系（Frenet坐标系）
  // 计算实际位置相对于参考点的横向偏差和纵向偏差
  double dx = ego_local_x - ref_x;
  double dy = ego_local_y - ref_y;
  
  // 纵向偏差（沿轨迹方向）
  double lon_error = dx * std::cos(ref_theta) + dy * std::sin(ref_theta);
  // 横向偏差（垂直轨迹方向）
  double lat_error = -dx * std::sin(ref_theta) + dy * std::cos(ref_theta);
  // 航向偏差
  double heading_error = NormalizeAngle(ego_local_heading - ref_theta);
  double heading_error_deg = heading_error * 180.0 / M_PI;

  AINFO << "CheckCurrentPointDeviation: hist_age=" << min_time_diff << "s, nearest_idx=" << nearest_idx
        << ", lon_error=" << lon_error << " m"
        << ", lat_error=" << lat_error << " m"
        << ", heading_error=" << heading_error_deg << " deg"
        << ", min_dist=" << min_distance << " m";

  // 参数阈值（TBD）
  double lat_threshold = config_.trajectory_deviation_lat_threshold();  // 默认0.5m
  double heading_threshold = config_.trajectory_deviation_heading_threshold();  // 默认5deg

  // 当前点主要检查横向偏差和航向偏差
  bool lat_exceeded = std::abs(lat_error) > lat_threshold;
  bool heading_exceeded = std::abs(heading_error_deg) > heading_threshold;

  if (lat_exceeded || heading_exceeded) {
    current_point_exceed_counter_++;
    AINFO << "CheckCurrentPointDeviation: EXCEEDED lat=" << lat_exceeded 
          << ", heading=" << heading_exceeded 
          << ", counter=" << current_point_exceed_counter_;
  } else {
    current_point_exceed_counter_ = 0;
  }

  // 连续超限帧数判定（防抖）
  bool is_deviation = current_point_exceed_counter_ >= config_.trajectory_deviation_current_frame_window();
  
  auto debug = safety->mutable_safety_monitor_debug();
  debug->set_trajectory_current_lat_error(lat_error);
  debug->set_trajectory_current_heading_error(heading_error_deg);
  debug->set_trajectory_current_deviation(is_deviation);

  return is_deviation;
}

// 2. 未来点偏差检查：基于"前向预测"的Lookahead匹配
bool SafetyMonitor::CheckFuturePointDeviation(pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_trajectory_deviation()) {
    AINFO << "CheckFuturePointDeviation: disabled by config.";
    return false;
  }

  const auto& trajectory = local_view_.adc_trajectory->trajectory_point();
  if (trajectory.empty()) return false;

  // 预瞄时间（例如2.0秒）
  double T_lookahead = config_.trajectory_deviation_lookahead_time();  // 默认2.0s

  // 获取当前车辆状态（全局坐标）
  const auto& loc = *local_view_.localization;
  double ego_global_x = loc.position().x();
  double ego_global_y = loc.position().y();
  double ego_global_heading = loc.heading();
  double ego_speed = pnc::TruckStateProvider::speed();

  // 获取轨迹规划时的局部坐标系原点
  pnc::LocalizePose traj_origin;
  if (local_view_.adc_trajectory->has_localize_pose()) {
    const auto& proto_origin = local_view_.adc_trajectory->localize_pose();
    traj_origin.x = proto_origin.x();
    traj_origin.y = proto_origin.y();
    traj_origin.heading = proto_origin.theta();
  } else {
    AINFO << "CheckFuturePointDeviation: adc_trajectory has no localize_pose, skip.";
    return false;
  }

  // 将车辆位置转换到轨迹局部坐标系
  double ego_local_x, ego_local_y, ego_local_heading;
  GlobalToLocalTrajectory(ego_global_x, ego_global_y, ego_global_heading,
                          traj_origin, &ego_local_x, &ego_local_y, &ego_local_heading);

  // 规划端：在轨迹中找到 t_now + T_lookahead 时刻的目标点
  // 轨迹点的relative_time是相对于规划时刻的时间偏移
  // 需要找到relative_time ≈ T_lookahead的点
  double target_time = T_lookahead;
  int target_idx = -1;
  double min_time_diff = std::numeric_limits<double>::max();
  
  for (int i = 0; i < trajectory.size(); ++i) {
    double time_diff = std::abs(trajectory[i].relative_time() - target_time);
    if (time_diff < min_time_diff) {
      min_time_diff = time_diff;
      target_idx = i;
    }
  }

  if (target_idx < 0) {
    AINFO << "CheckFuturePointDeviation: cannot find target point at t=" << target_time;
    return false;
  }

  const auto& target_point = trajectory[target_idx];
  double target_x = target_point.path_point().x();
  double target_y = target_point.path_point().y();
  double target_theta = target_point.path_point().theta();

    // 增加详细日志，便于排查时间/索引/坐标差异
    AINFO << "CheckFuturePointDeviation: trajectory_size=" << trajectory.size()
      << ", target_idx=" << target_idx
      << ", target_relative_time=" << target_point.relative_time()
      << ", min_time_diff=" << min_time_diff;
    if (local_view_.adc_trajectory->has_header()) {
      AINFO << "CheckFuturePointDeviation: adc_trajectory.header.timestamp_sec="
        << local_view_.adc_trajectory->header().timestamp_sec()
        << ", lidar_ts=" << local_view_.adc_trajectory->header().lidar_timestamp()
        << ", camera_ts=" << local_view_.adc_trajectory->header().camera_timestamp()
        << ", radar_ts=" << local_view_.adc_trajectory->header().radar_timestamp();
    }
    if (local_view_.localization && local_view_.localization->has_header()) {
      AINFO << "CheckFuturePointDeviation: localization.header.timestamp_sec="
        << local_view_.localization->header().timestamp_sec();
    }
    AINFO << "CheckFuturePointDeviation: target_point_index=" << target_idx
      << ", target_path_x=" << target_x << ", target_path_y=" << target_y
      << ", target_theta=" << target_theta;

    // 额外打印轨迹原点与定位全局位姿，以及与当前时间的差值，便于定位时序/原点问题
    double now_sec = pnc::Time::NowInSeconds();
    if (local_view_.adc_trajectory->has_localize_pose()) {
      const auto& proto_origin = local_view_.adc_trajectory->localize_pose();
      AINFO << "CheckFuturePointDeviation: traj_origin.x=" << proto_origin.x()
            << ", traj_origin.y=" << proto_origin.y()
            << ", traj_origin.theta=" << proto_origin.theta();
    }
    if (local_view_.localization) {
      const auto& loc_glob = *local_view_.localization;
      AINFO << "CheckFuturePointDeviation: localization.global_x=" << loc_glob.position().x()
            << ", global_y=" << loc_glob.position().y()
            << ", heading=" << loc_glob.heading();
    }
    if (local_view_.adc_trajectory->has_header()) {
      AINFO << "CheckFuturePointDeviation: now - adc_header = "
            << now_sec - local_view_.adc_trajectory->header().timestamp_sec();
    }
    if (local_view_.localization && local_view_.localization->has_header()) {
      AINFO << "CheckFuturePointDeviation: now - localization_header = "
            << now_sec - local_view_.localization->header().timestamp_sec();
    }

  // 实际端：假设车辆保持当前速度、加速度和航向不变，推算T_lookahead秒后车辆会开到哪里
  // 获取当前加速度（从定位获取）
  double ego_acceleration = loc.linear_acceleration().x();  // 纵向加速度(m/s²)
  
  // 匀加速直线运动模型：P_predict = P_ego + v·t + 0.5·a·t²
  double predict_x = ego_local_x + 
                     ego_speed * std::cos(ego_local_heading) * T_lookahead +
                     0.5 * ego_acceleration * std::cos(ego_local_heading) * T_lookahead * T_lookahead;
  double predict_y = ego_local_y + 
                     ego_speed * std::sin(ego_local_heading) * T_lookahead +
                     0.5 * ego_acceleration * std::sin(ego_local_heading) * T_lookahead * T_lookahead;

  // 在目标点处建立局部坐标系，计算预测位置相对于目标点的偏差
  double dx = predict_x - target_x;
  double dy = predict_y - target_y;
  
  // 纵向偏差
  double lon_error = dx * std::cos(target_theta) + dy * std::sin(target_theta);
  // 横向偏差
  double lat_error = -dx * std::sin(target_theta) + dy * std::cos(target_theta);
  // 航向偏差（假设保持当前航向）
  double heading_error = NormalizeAngle(ego_local_heading - target_theta);
  double heading_error_deg = heading_error * 180.0 / M_PI;

  AINFO << "CheckFuturePointDeviation: T_lookahead=" << T_lookahead << " s"
        << ", ego_speed=" << ego_speed << " m/s, ego_accel=" << ego_acceleration << " m/s²"
        << ", predict_x=" << predict_x << ", predict_y=" << predict_y
        << ", target_x=" << target_x << ", target_y=" << target_y
        << ", lon_error=" << lon_error << " m"
        << ", lat_error=" << lat_error << " m"
        << ", heading_error=" << heading_error_deg << " deg";

  // 参数阈值（TBD）
  // 未来点：纵向阈值较大（考虑加减速影响），横向和航向正常
  double lon_threshold = config_.trajectory_deviation_future_lon_threshold();  // 默认2.0m
  double lat_threshold = config_.trajectory_deviation_lat_threshold();  // 默认0.5m
  double heading_threshold = config_.trajectory_deviation_heading_threshold();  // 默认5deg

  // 检查纵向、横向和航向偏差
  bool lon_exceeded = std::abs(lon_error) > lon_threshold;
  bool lat_exceeded = std::abs(lat_error) > lat_threshold;
  bool heading_exceeded = std::abs(heading_error_deg) > heading_threshold;

  if (lon_exceeded || lat_exceeded || heading_exceeded) {
    future_point_exceed_counter_++;
    AINFO << "CheckFuturePointDeviation: EXCEEDED lon=" << lon_exceeded 
          << ", lat=" << lat_exceeded 
          << ", heading=" << heading_exceeded 
          << ", counter=" << future_point_exceed_counter_;
  } else {
    future_point_exceed_counter_ = 0;
  }

  // 连续超限帧数判定（防抖）
  bool is_deviation = future_point_exceed_counter_ >= config_.trajectory_deviation_future_frame_window();

  auto debug = safety->mutable_safety_monitor_debug();
  debug->set_trajectory_future_lon_error(lon_error);
  debug->set_trajectory_future_lat_error(lat_error);
  debug->set_trajectory_future_heading_error(heading_error_deg);
  debug->set_trajectory_future_deviation(is_deviation);

  return is_deviation;
}

  // 3. 历史点偏差检查：基于"固定时间滞后"的追溯匹配
bool SafetyMonitor::CheckHistoryPointDeviation(pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_trajectory_deviation()) {
    AINFO << "CheckHistoryPointDeviation: disabled by config.";
    return false;
  }

  // 滞后时间（例如2.0秒）
  double T_lag = config_.trajectory_deviation_lag_time();  // 默认2.0s
  double current_time = pnc::Time::NowInSeconds();
  double target_time = current_time - T_lag;

  // 在缓存队列里找 t_now - T_lag 时刻下发的规划点
  const TrajectorySnapshot* target_snapshot = nullptr;
  double min_time_diff = std::numeric_limits<double>::max();

  for (const auto& snapshot : trajectory_history_) {
    double time_diff = std::abs(snapshot.timestamp - target_time);
    if (time_diff < min_time_diff) {
      min_time_diff = time_diff;
      target_snapshot = &snapshot;
    }
  }

  if (!target_snapshot || min_time_diff > 0.5) {  // 允许0.5s的时间误差
    AINFO << "CheckHistoryPointDeviation: cannot find historical snapshot at t=" 
          << target_time << ", min_diff=" << min_time_diff;
    return false;
  }

  // 获取历史规划轨迹的第一个点（即当时规划轨迹的起点，对应当时的车辆位置）
  if (target_snapshot->trajectory.empty()) {
    AINFO << "CheckHistoryPointDeviation: historical trajectory is empty.";
    return false;
  }

  // 使用历史快照中存储的ego_pose（当时车辆在局部坐标系下的位置）
  // 以及当前车辆的全局位置，转换到同一坐标系进行比较
  const auto& hist_ego_pose = target_snapshot->ego_pose;
  
  // 获取当前车辆位置（全局坐标）
  const auto& loc = *local_view_.localization;
  double ego_global_x = loc.position().x();
  double ego_global_y = loc.position().y();
  double ego_global_heading = loc.heading();

  // 将当前车辆位置转换到历史轨迹的局部坐标系
  pnc::LocalizePose hist_traj_origin;
  hist_traj_origin.x = hist_ego_pose.x();
  hist_traj_origin.y = hist_ego_pose.y();
  hist_traj_origin.heading = hist_ego_pose.theta();

  double ego_local_x, ego_local_y, ego_local_heading;
  GlobalToLocalTrajectory(ego_global_x, ego_global_y, ego_global_heading,
                          hist_traj_origin, &ego_local_x, &ego_local_y, &ego_local_heading);

  // 核心逻辑修正：
  // 对比的是“当前时刻的实际位置”与“2秒前规划中针对当前时刻的目标点”
  // 目标点在历史轨迹中的 relative_time 应等于 (current_time - snapshot_timestamp)
  double delta_t = current_time - target_snapshot->timestamp;
  
  int target_idx = -1;
  double min_traj_time_diff = std::numeric_limits<double>::max();
  const auto& trajectory = target_snapshot->trajectory;
  
  for (size_t i = 0; i < trajectory.size(); ++i) {
    double time_diff = std::abs(trajectory[i].relative_time() - delta_t);
    if (time_diff < min_traj_time_diff) {
      min_traj_time_diff = time_diff;
      target_idx = i;
    }
  }

  if (target_idx < 0 || min_traj_time_diff > 0.5) {
    AINFO << "CheckHistoryPointDeviation: cannot find target point in history trajectory at relative_time=" 
          << delta_t << " (min_diff=" << min_traj_time_diff << ")";
    return false;
  }

  const auto& hist_target_point = trajectory[target_idx];
  double target_x = hist_target_point.path_point().x();
  double target_y = hist_target_point.path_point().y();
  double target_theta = hist_target_point.path_point().theta();

  // 计算当前实际位置相对于历史规划目标点的偏差
  double dx = ego_local_x - target_x;
  double dy = ego_local_y - target_y;
  
  // 纵向偏差
  double lon_error = dx * std::cos(target_theta) + dy * std::sin(target_theta);
  // 横向偏差
  double lat_error = -dx * std::sin(target_theta) + dy * std::cos(target_theta);
  // 航向偏差
  double heading_error = NormalizeAngle(ego_local_heading - target_theta);
  double heading_error_deg = heading_error * 180.0 / M_PI;

  AINFO << "CheckHistoryPointDeviation: T_lag=" << T_lag << " s"
        << ", delta_t=" << delta_t << " s"
        << ", target_idx=" << target_idx
        << ", target_x=" << target_x << ", target_y=" << target_y
        << ", ego_local_x=" << ego_local_x << ", ego_local_y=" << ego_local_y
        << ", lon_error=" << lon_error << " m"
        << ", lat_error=" << lat_error << " m"
        << ", heading_error=" << heading_error_deg << " deg";

  // 参数阈值（TBD）
  // 历史点：纵向误差虽然反映位移，但也作为检查项（阈值较大）
  double lon_threshold = config_.trajectory_deviation_history_lon_threshold();  // 默认2.0m
  double lat_threshold = config_.trajectory_deviation_lat_threshold();  // 默认0.5m
  double heading_threshold = config_.trajectory_deviation_heading_threshold();  // 默认5deg

  bool lon_exceeded = std::abs(lon_error) > lon_threshold;
  bool lat_exceeded = std::abs(lat_error) > lat_threshold;
  bool heading_exceeded = std::abs(heading_error_deg) > heading_threshold;

  if (lon_exceeded || lat_exceeded || heading_exceeded) {
    history_point_exceed_counter_++;
    AINFO << "CheckHistoryPointDeviation: EXCEEDED lon=" << lon_exceeded 
          << ", lat=" << lat_exceeded 
          << ", heading=" << heading_exceeded 
          << ", counter=" << history_point_exceed_counter_;
  } else {
    history_point_exceed_counter_ = 0;
  }

  // 连续超限帧数判定（防抖）
  bool is_deviation = history_point_exceed_counter_ >= config_.trajectory_deviation_history_frame_window();

  auto debug = safety->mutable_safety_monitor_debug();
  debug->set_trajectory_history_lon_error(lon_error);
  debug->set_trajectory_history_lat_error(lat_error);
  debug->set_trajectory_history_heading_error(heading_error_deg);
  debug->set_trajectory_history_deviation(is_deviation);

  return is_deviation;
}

}  // namespace safety
}  // namespace deepway