/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "safety_monitor.h"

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

  // 1. check longitudinal safety based on planning trajectory 轨迹检查安全监控
  if (!CheckPlanningTrajectory(safety)) {
    AERROR << "CheckPlanningTrajectory Failed.";
    safety->set_error_code(pnc::SafetyOutput::CHECK_PLANNING_TRAJECTORY_ERROR);
  }

  // 1.1 check occ based planning trajectory 安全监控基于障碍物占用的轨迹检查
  if (!CheckOccPlanningTrajectory(safety)) {
    AERROR << "CheckOccPlanningTrajectory Failed.";
    safety->set_error_code(
        pnc::SafetyOutput::CHECK_OCC_PLANNING_TRAJECTORY_ERROR);
  }

  // 5. check planner sway 规划器摇摆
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

  // 4. check slippery road condition 路面打滑
  if (!CheckSlipperyRoadCondition(safety)) {
    AERROR << "CheckSlipperyRoadCondition Failed.";
    safety->set_error_code(pnc::SafetyOutput::CHECK_SLIPPERY_ROAD_ERROR);
  }

  // 3. check insufficient braking capacity 制动不足
  if (!CheckInsufficientBrakingCapacity(safety)) {
    AERROR << "CheckInsufficientBrakingCapacity Failed.";
    safety->set_error_code(pnc::SafetyOutput::CHECK_INSUFFICIENT_BRAKING_ERROR);
  }

  // 2.1 check vehicle drifting risk  甩尾
  if (!CheckVehicleDriftingCondition(safety)) {
    AERROR << "CheckVehicleDriftingCondition Failed.";
    safety->set_error_code(pnc::SafetyOutput::CHECK_VEHICLE_ROLLOVER_ERROR);
  }

  // 2. check vehicle rollover risk  侧翻
  if (!CheckVehicleRolloverCondition(safety)) {
    AERROR << "CheckVehicleRolloverCondition Failed.";
    safety->set_error_code(pnc::SafetyOutput::CHECK_VEHICLE_ROLLOVER_ERROR);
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
    } else {
      check_unknown_type_count_++;
      AERROR << "detecte unknown risk_type. ";
    }
  }
  last_risk_level_ = risk_level;
  AINFO << "check_planning_trajectory_warning_count: "
        << check_planning_trajectory_warning_count_
        << " , check_occ_planning_trajectory_warning_count: "
        << check_occ_planning_trajectory_warning_count_;
  AINFO << "check_planning_planner_sway_error_count: "
        << check_planning_planner_sway_error_count_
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
  
  // if (control_command->linear_acceleration().x() > config_.control_cmd_dec_threshold() &&
  //     !vehicle_in_toll_station_) {
  //   AINFO << "CheckOccPlanningTrajectory control cmd and & toll gate. ";
  //   return true;
  // }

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
  AINFO << "CheckPlanningPlannerSway steer angle: " << steer_angle;
  double now = pnc::Time::NowInSeconds();

  // 清理超过总时间窗口的摆动事件
  auto it = sway_events_.begin();
  while (it != sway_events_.end()) {
    if (now - it->timestamp > config_.kswaytotalwindow()) {
      it = sway_events_.erase(it);
    } else {
      ++it;
    }
  }

  // 当前方向盘角度超过阈值，进行状态机处理
  if (steer_angle > config_.kswayangleth()) {   // 左转超阈值
    if (current_sway_state_ == 2 &&   // 上一次是右转超阈值
        (now - last_right_exceed_time_) <= config_.kswaytimewindow()) {
      // 3秒内从右转超阈值变为左转超阈值，计为一次摆动
      AINFO << "CheckPlanningPlannerSway detected: right -> left, time diff: "
            << now - last_right_exceed_time_;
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
  } else if (steer_angle < -config_.kswayangleth()) {  // 右转超阈值
    if (current_sway_state_ == 1 &&   // 上一次是左转超阈值
        (now - last_left_exceed_time_) <= config_.kswaytimewindow()) {
      // 3秒内从左转超阈值变为右转超阈值，计为一次摆动
      AINFO << "CheckPlanningPlannerSway detected: left -> right, time diff: "
            << now - last_left_exceed_time_;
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
  } else {
    // 角度小于阈值，重置状态机
    if (now - last_left_exceed_time_ > config_.kswaytotalwindow() &&
    now - last_right_exceed_time_ > config_.kswaytotalwindow()) {
      current_sway_state_ = 0;
      last_left_exceed_time_ = 0.0;
      last_right_exceed_time_ = 0.0;
    }
  }
  AINFO << "CheckPlanningPlannerSway current_sway_state_= " << current_sway_state_
        << " , last_left_exceed_time_= " << last_left_exceed_time_
        << " , last_right_exceed_time_= " << last_right_exceed_time_
        << " , now= " << now
        << " , rightswaytimewindow=" << now - last_right_exceed_time_
        << " , leftswaytimewindow=" << now - last_left_exceed_time_
        << " , sway_events_.size()= " << sway_events_.size();
  // 判断摆动次数是否达到风险阈值
  bool is_sway_flg = false;
  if (sway_events_.size() >= static_cast<int>(config_.kswayminswaycount())) {
    AINFO << "CheckPlanningPlannerSway Planning trajectory causes vehicle sway, count = "
          << sway_events_.size() ;
    AWARN << "CheckPlanningPlannerSway PlanningPlannerSwayError.";
    is_sway_flg = true;
  }

  bool active_sway = KeepActiveWithHold(is_sway_flg, &active_sway_start_time_ms_);

  if (active_sway) {
    safety->set_risk_type(pnc::SafetyOutput::PLANNING_PLANNER_SWAY_ERROR);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
  }

  auto debug = safety->mutable_safety_monitor_debug();
  debug->set_is_sway(active_sway);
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

  double vehicle_speed = local_view_.localization->linear_velocity().x();
  if (vehicle_speed * 3.6 <= config_.drifting_speed_threshold()) {
    AINFO << "CheckVehicleDriftingCondition disable check vehicle drifting in low speed condition.";
    return true;
  }
  if (!local_view_.localization->has_header()) {
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_LOCALIZATION_ERROR);
    AERROR << "CheckVehicleDriftingCondition not received localization.";
    return true;
  }
  double vehicle_lat_acceleration =
      local_view_.localization->linear_acceleration().y();
  if (std::fabs(vehicle_lat_acceleration) < 3.0 &&
      !FLAGS_vehicle_drifting_test) {
    AINFO << "CheckVehicleDriftingCondition disable check vehicle drifting by Ay: "
          << vehicle_lat_acceleration;
    return true;
  }

  bool steer_angle_speed_isvalid =
      local_view_.chassis_info->steer_info().steer_angle_speed_isvalid();
  bool steer_angle_speed =
      local_view_.chassis_info->steer_info().steer_angle_speed();

  if (steer_angle_speed_isvalid && steer_angle_speed > 200.0) {
    AINFO << "CheckVehicleDriftingCondition steer change too fast, steer_angle_speed: " << steer_angle_speed;
    return true;
  }

  bool steer_valid =
      local_view_.chassis_info->steer_info().steer_angle_isvalid();
  double steer = local_view_.chassis_info->steer_info().steer_angle_actual();
  double front_delta = steer / 1423.9 * (steer_valid ? 1 : 0);

  double vehicle_yaw_rate = local_view_.localization->angular_velocity().z();

  double kv = 0.04;
  // cal reference yaw rate
  double yaw_rate_reference =
      vehicle_speed * front_delta /
      (wheel_base_tractor_ * (1 + kv * vehicle_speed * vehicle_speed));

  debug->set_yaw_rate_reference(yaw_rate_reference);

  if (vehicle_yaw_rate - yaw_rate_reference >
      config_.vehicle_yaw_rate_threshold()) {
    vehicle_drifting_timer_++;
  } else {
    vehicle_drifting_timer_ = 0;
  }
  AINFO << "CheckVehicleDriftingCondition: yaw_rate_reference: " << yaw_rate_reference
        << " , vehicle_yaw_rate: " << vehicle_yaw_rate
        << " , vehicle_drifting_timer: " << vehicle_drifting_timer_;
  debug->set_vehicle_drifting_timer(vehicle_drifting_timer_);

  bool is_drifting_flg = false;
  if (vehicle_drifting_timer_ * 1 / FLAGS_safety_monitor_loop_rate >
          config_.vehicle_drifting_timer() ||
      FLAGS_vehicle_drifting_test) {
    AWARN << "CheckVehicleDriftingCondition vehicle drifting risk";
    is_drifting_flg = true;
  }

  bool active_drifting = KeepActiveWithHold(is_drifting_flg, &active_drifting_start_time_ms_);

  if (active_drifting) {
    safety->set_risk_type(pnc::SafetyOutput::VEHICLE_DRIFTING_RISK);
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

}  // namespace safety
}  // namespace deepway