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
  AINFO << "safety monitor config: ";
  AINFO << config_.DebugString();
  return true;
}

bool SafetyMonitor::Process(const LocalView& local_view,
                            pnc::SafetyOutput* const safety) {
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

  AINFO << "status: " << status;
  // if (!status) {
  //   AERROR << "Truck State Provider Update Failed.";
  //   safety->set_error_code(pnc::SafetyOutput::UPDATE_VEHICLE_STATE_ERROR);
  //   return false;
  // }

  // pnc::TruckState truck_state = pnc::TruckStateProvider::GetTruckState();
  // pnc::LocalizePose localize_pose = pnc::TruckStateProvider::localize_pose();

  // 1. check longitudinal safety based on planning trajectory 轨迹检查安全监控
  if (!CheckPlanningTrajectory(safety)) {
    AERROR << "CheckLonSafety Failed.";
    safety->set_error_code(pnc::SafetyOutput::CHECK_PLANNING_TRAJECTORY_ERROR);
  }

  // 1.1 check occ based planning trajectory 安全监控基于障碍物占用的轨迹检查
  if (!CheckOccPlanningTrajectory(safety)) {
    AERROR << "CheckOccPlanningTrajectory Failed.";
    safety->set_error_code(
        pnc::SafetyOutput::CHECK_OCC_PLANNING_TRAJECTORY_ERROR);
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

  //
  InformationStatistics(safety);

  return true;
}

void SafetyMonitor::InformationStatistics(pnc::SafetyOutput* const safety) {
  auto risk_level = safety->risk_level();
  auto risk_type = safety->risk_type();

  if (risk_level == pnc::SafetyOutput::WARNING &&
      last_risk_level_ != pnc::SafetyOutput::WARNING) {
    // different type.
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
    } else {
      check_unknown_type_count_++;
      AERROR << "unknown type. ";
    }
  }

  last_risk_level_ = risk_level;

  AINFO << "check_planning_trajectory_warning_count_: "
        << check_planning_trajectory_warning_count_
        << " , check_occ_planning_trajectory_warning_count_: "
        << check_occ_planning_trajectory_warning_count_
        << " , check_vehicle_rollover_warning_count_: "
        << check_vehicle_rollover_warning_count_
        << " , check_vehicle_drifting_warning_count_: "
        << check_vehicle_drifting_warning_count_
        << " , check_insufficient_braking_warning_count_: "
        << check_insufficient_braking_warning_count_
        << " , check_slippery_warning_count_: " << check_slippery_warning_count_
        << " , check_unknown_type_count_: " << check_unknown_type_count_;
}

bool SafetyMonitor::CheckPlanningTrajectory(pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_planning_trajectory()) {
    AINFO << "skip CheckPlanningTrajectory by config. ";
    return true;
  }

  // Check Generated Trajectory with predicted obstacles
  auto prediction_obstacles =
      local_view_.prediction_obstacles->prediction_obstacle();

  if (prediction_obstacles.empty()) {
    AINFO << "no obstacles in road.";
    // safety->set_error_code(pnc::SafetyOutput::CHECK_INPUT_ERROR);
    return true;
  }

  auto debug = safety->mutable_safety_monitor_debug();

  auto planned_trajectory = local_view_.adc_trajectory->trajectory_point();
  // double total_path_time = local_view_.adc_trajectory->total_path_time();

  if (planned_trajectory.empty()) {
    AINFO << "planned trajectory is empty.";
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

  for (auto trajectory_point : planned_trajectory) {  // trajectory_point
    is_overlap_ = false;

    // find relative time larger than zero
    relative_time_ = trajectory_point.relative_time();

    if (relative_time_ < 0.0) {
      AINFO << "relative less than zero";
      continue;
    } else {
      if (relative_time_ - last_relative_time_ <= 0.08) {
        AINFO << "two points too near.";
        last_relative_time_ = relative_time_;
        continue;
      }

      last_relative_time_ = relative_time_;
    }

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

    for (auto prediction_obstacle : prediction_obstacles) {
      //==================== bbbbbb ====================
      const double obstacle_length =
          prediction_obstacle.perception_obstacle().length();
      const double obstacle_width =
          prediction_obstacle.perception_obstacle().width();
      const double obstacle_theta =
          prediction_obstacle.perception_obstacle().heading();

      if (prediction_obstacle.prediction_trajectory().empty() &&
          relative_time_ < 0.1) {  // no Trajectory
        auto obstacle_box =
            pnc::Box2d(prediction_obstacle.perception_obstacle().position().x(),
                       prediction_obstacle.perception_obstacle().position().y(),
                       obstacle_theta, obstacle_length, obstacle_width);

        if (vehicle_box.IsOverlap(obstacle_box)) {
          AERROR << "vehicle_box overlap obstacle_box. ";
          is_overlap_ = true;
          debug->set_target_obstacle_id(
              prediction_obstacle.perception_obstacle().id());
          debug->set_target_obstacle_lon_distance(
              prediction_obstacle.perception_obstacle().position().x());
          break;
        }
        break;

      } else {
        for (auto obs_prediction_trajectory :
             prediction_obstacle.prediction_trajectory()) {
          //==================== aaaaa //====================
          // PredictionTrajectory

          for (auto point : obs_prediction_trajectory.trajectory()
                                .trajectory_point())  // point
          {
            if (point.relative_time() < relative_time_) {
              continue;
            }
            // generated obs box
            auto obstacle_box = pnc::Box2d(
                point.path_point().x(), point.path_point().y(),
                point.path_point().theta(), obstacle_length, obstacle_width);

            if (vehicle_box.IsOverlap(obstacle_box)) {
              AERROR << "predicted vehicle_box overlap obstacle_box. ";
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

  if (!is_overlap_) {
    AINFO << "no overlap.";
    safety->set_risk_type(pnc::SafetyOutput::NO_RISK_TYPE);
    safety->set_risk_level(pnc::SafetyOutput::NO_RISK);
  } else {
    AERROR << "planned trajectory overlap with obstacles.";
    safety->set_risk_type(pnc::SafetyOutput::TRAJECTORY_OVERLAP_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
  }

  const double task_end_time = pnc::Time::NowInMilliSeconds();
  AINFO << "CheckPlanningTrajectory cost time: "
        << task_end_time - task_start_time;

  return true;
}

bool SafetyMonitor::CheckOccPlanningTrajectory(
    pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_occ_planning_trajectory()) {
    AINFO << "skip CheckOccPlanningTrajectory by config. ";
    return true;
  }
  auto debug = safety->mutable_safety_monitor_debug();
  // auto occ_polygons = local_view_.occ_detection->polygons();
  auto occ_polygons = local_view_.occ_detection->occ_obstacles();

  if (!local_view_.occ_detection->has_header()) {
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR);
    return true;
  }

  if (occ_polygons.empty()) {
    // safety->set_error_code(pnc::SafetyOutput::CHECK_INPUT_ERROR);
    AINFO << "no occ detection in road.";
    return true;
  }

  auto planned_trajectory = local_view_.adc_trajectory->trajectory_point();

  if (planned_trajectory.empty()) {
    safety->set_error_code(pnc::SafetyOutput::PLANNED_TRAJECTORY_EMPTY_ERROR);
    AINFO << "planned trajectory is empty.";
    return true;
  }

  auto map_mark_info = local_view_.mapmark_info;
  if (map_mark_info && map_mark_info->has_header()) {
    if (map_mark_info->toll_warning_state() >= pnc::MapmarkInfo::APPROACH &&
        map_mark_info->toll_distance() < 100.0) {
      vehicle_in_toll_station_ = true;
      AINFO << "vehicle in toll in map.";
    }
  }

  if (FLAGS_vehicle_in_toll_station) {
    vehicle_in_toll_station_ = true;  // read from map
    AINFO << "vehicle in toll for debug.";
  }

  auto control_command = local_view_.control_command;
  if (!control_command->has_header()) {
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_CONTROL_CMD_ERROR);
    return true;
  }

  if (control_command->decelerate() > config_.control_cmd_dec_threshold() &&
      !vehicle_in_toll_station_) {
    AINFO << "control cmd and & toll gate. ";
    return true;
  }

  double ego_speed = pnc::TruckStateProvider::speed();
  if ((ego_speed * 3.6) > config_.occ_speed_threshold()) {
    AINFO << "vehicle speed too high. ";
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

  for (auto trajectory_point : planned_trajectory) {  // trajectory_point
    is_overlap_occ_ = false;
    // find relative time larger than zero
    relative_time_ = trajectory_point.relative_time();
    if (relative_time_ < 0.0 || trajectory_point.path_point().x() > 25.0) {
      // AINFO << "relative less than zero";
      continue;
    } else {
      if (relative_time_ - last_relative_time_ <= 0.08) {
        // AINFO << "two points too near.";
        last_relative_time_ = relative_time_;
        continue;
      }
      last_relative_time_ = relative_time_;
    }

    if (std::fabs(trajectory_point.path_point().x() - last_path_point_x_) <
        0.2) {
      last_path_point_x_ = trajectory_point.path_point().x();
      continue;
    } else {
      last_path_point_x_ = trajectory_point.path_point().x();
    }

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
    // AINFO << "vehicle_length: " << vehicle_length
    //       << " ,vehicle_width: " << vehicle_width;
    
    for (const auto& occ_polygon : occ_polygons) {
      for (auto occ_point : occ_polygon.points()) {
        if (occ_point.x() < config_.occ_point_x_threshold() ||
            std::fabs(occ_point.y()) > config_.occ_point_y_threshold()) {
          AINFO << "ignore occ points, x: " << occ_point.x()
                << " , y: " << occ_point.y();
          continue;
        }

        const double distance =
            sqrt((last_occ_x_ - occ_point.x()) * (last_occ_x_ - occ_point.x()) +
                (last_occ_y_ - occ_point.y()) * (last_occ_y_ - occ_point.y()));
        if (distance < 0.3) {
          AINFO << "occ points too near. ";
          continue;
        }

        last_occ_x_ = occ_point.x();
        last_occ_y_ = occ_point.y();

        const double obstacle_length = 0.2;
        const double obstacle_width = 0.2;
        const double obstacle_theta = 0.0;

        auto obstacle_box =
            pnc::Box2d(occ_point.x(), occ_point.y(), obstacle_theta,
                      obstacle_length, obstacle_width);

        if (vehicle_box.IsOverlap(obstacle_box)) {
          AERROR << "vehicle_box overlap obstacle_box. ";
          is_overlap_occ_ = true;
          debug->set_occ_x(occ_point.x());
          debug->set_occ_y(occ_point.y());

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
    AINFO << "is_overlap_occ_timer: " << is_overlap_occ_timer_;
  } else {
    is_overlap_occ_timer_ = 0;
  }

  debug->set_is_overlap(is_overlap_);
  debug->set_is_overlap_occ(is_overlap_occ_);
  debug->set_is_overlap_occ_timer(is_overlap_occ_timer_);

  if (is_overlap_occ_timer_ > config_.is_overlap_occ_timer()) {
    AERROR << "planned trajectory overlap with occ.";
    safety->set_risk_type(pnc::SafetyOutput::OCC_TRAJECTORY_OVERLAP_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
  }

  const double task_end_time = pnc::Time::NowInMilliSeconds();
  AINFO << "CheckOccPlanningTrajectory cost time: "
        << task_end_time - task_start_time;

  return true;
}

bool SafetyMonitor::CheckInsufficientBrakingCapacity(
    pnc::SafetyOutput* const safety) {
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
    // ADEBUG << "QQQQQQQQQQQQQ";
    return true;
  } else {
    vehicle_mass_estimated_flg_ = false;
    // vehicle_mass_estimated_timer_ = 0;
    // ADEBUG << "WWWWWWWWWWWWWW";
  }

  if (!local_view_.control_command->has_header()) {
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_CONTROL_CMD_ERROR);
    AERROR << "not received control command.";
    return true;
  }

  double control_mass =
      pnc::Clamp(local_view_.control_command->vehicle_mass(), 11000.0, 50000.0);

  // control_mass = 500000;

  // double ebs_mass = FLAGS_ebs_mass_for_test;
  double ebs_mass =
      local_view_.chassis_info->vehicle_body_info().vehicle_mass_kg();

  AINFO << "control vehicle mass : " << control_mass
        << "ebs vehicle mass : " << ebs_mass;

  if (control_mass - ebs_mass > config_.vehicle_mass_diff_threshold()) {
    insufficient_braking_timer_++;
    AINFO << "insufficient_braking_timer: " << insufficient_braking_timer_;

  } else {
    insufficient_braking_timer_ = 0;
  }

  debug->set_insufficient_braking_timer(insufficient_braking_timer_);

  if (insufficient_braking_timer_ * 1 / FLAGS_safety_monitor_loop_rate >
      config_.insufficient_braking_skip_timer()) {
    AERROR << "insufficient braking capacity.";
    safety->set_risk_type(pnc::SafetyOutput::INSUFFICIENT_BRAKING_CAPACITY);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
  }

  return true;
}

bool SafetyMonitor::CheckSlipperyRoadCondition(
    pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_slippery_road()) {
    AINFO << "skip CheckSlipperyRoadCondition by config. ";
    return true;
  }

  if (!local_view_.chassis_info->vehicle_body_info().has_header()) {
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_VEHICLE_BODY_ERROR);
    AERROR << "not received wiper status.";
    return true;
  }

  auto debug = safety->mutable_safety_monitor_debug();

  // 1. vehicle status
  bool wiper_valid =
      local_view_.chassis_info->vehicle_body_info().wiper_valid();
  auto wiper_status = local_view_.chassis_info->vehicle_body_info().wiper();

  AINFO << "wiper_valid : " << wiper_valid
        << " , wiper_status: " << wiper_status
        << " , high_speed_wiper_timer: " << high_speed_wiper_timer_;

  if (wiper_valid && wiper_status == uint(6)) {
    high_speed_wiper_timer_++;
  } else {
    high_speed_wiper_timer_ = 0;
  }

  debug->set_high_speed_wiper_timer(high_speed_wiper_timer_);

  if (high_speed_wiper_timer_ * 1 / FLAGS_safety_monitor_loop_rate >
      config_.high_speed_wiper_timer()) {
    AERROR << "slip road by wiper.";
    safety->set_risk_type(pnc::SafetyOutput::SLIPPERY_ROAD_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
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
    AINFO << "disable slip rate cal because of low vehicle speed. ";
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
    AERROR << "slip road by slip rate.";
    safety->set_risk_type(pnc::SafetyOutput::SLIPPERY_ROAD_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
    return true;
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
    AERROR << "slip road by slip rate.";
    safety->set_risk_type(pnc::SafetyOutput::SLIPPERY_ROAD_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
    return true;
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
    AERROR << "slip road by slip rate.";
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
    AERROR << "slip road by slip rate.";
    // safety->set_risk_type(pnc::SafetyOutput::SLIPPERY_ROAD_RISK);
    // safety->set_risk_level(pnc::SafetyOutput::WARNING);
    // return true;
  }

  return true;
}

bool SafetyMonitor::CheckVehicleRolloverCondition(
    pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_vehicle_rollover()) {
    AINFO << "skip CheckVehicleRolloverCondition by config. ";
    return true;
  }

  if (!local_view_.localization->has_header()) {
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_LOCALIZATION_ERROR);
    AERROR << "not received localization.";
    return true;
  }
  auto debug = safety->mutable_safety_monitor_debug();

  double vehicle_speed = local_view_.localization->linear_velocity().x();
  double vehicle_yaw_rate = local_view_.localization->angular_velocity().z();

  double vehicle_lat_acceleration =
      local_view_.localization->linear_acceleration().y();

  AINFO << "vehicle_lat_acceleration loc : " << vehicle_lat_acceleration
        << "vehicle_lat_acceleration cal: " << vehicle_speed * vehicle_yaw_rate;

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
  AINFO << "LTR: " << ltr
        << "vehicle_rollover_timer: " << vehicle_rollover_timer_;
  debug->set_vehicle_rollover_timer(vehicle_rollover_timer_);

  if (vehicle_rollover_timer_ * 1 / FLAGS_safety_monitor_loop_rate >
          config_.vehicle_rollover_timer() ||
      FLAGS_vehicle_rollover_test) {
    AERROR << "vehicle rollover risk.";
    safety->set_risk_type(pnc::SafetyOutput::VEHICLE_ROLLOVER_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
  }

  return true;
}

bool SafetyMonitor::CheckVehicleDriftingCondition(
    pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_vehicle_drifting()) {
    AINFO << "skip CheckVehicleDriftingCondition by config. ";
    return true;
  }

  auto debug = safety->mutable_safety_monitor_debug();

  double vehicle_speed = local_view_.localization->linear_velocity().x();
  if (vehicle_speed * 3.6 <= config_.drifting_speed_threshold()) {
    AINFO << "disable check vehicle drifting in low speed condition.";
    return true;
  }
  if (!local_view_.localization->has_header()) {
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_LOCALIZATION_ERROR);
    AERROR << "not received localization.";
    return true;
  }
  double vehicle_lat_acceleration =
      local_view_.localization->linear_acceleration().y();
  if (std::fabs(vehicle_lat_acceleration) < 3.0 &&
      !FLAGS_vehicle_drifting_test) {
    AINFO << "disable check vehicle drifting by ay: "
          << vehicle_lat_acceleration;
    return true;
  }

  bool steer_angle_speed_isvalid =
      local_view_.chassis_info->steer_info().steer_angle_speed_isvalid();
  bool steer_angle_speed =
      local_view_.chassis_info->steer_info().steer_angle_speed();

  if (steer_angle_speed_isvalid && steer_angle_speed > 200.0) {
    AINFO << "steer change too fast, steer_angle_speed: " << steer_angle_speed;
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
  AINFO << "yaw_rate_reference: " << yaw_rate_reference
        << " , vehicle_yaw_rate: " << vehicle_yaw_rate
        << " , vehicle_drifting_timer: " << vehicle_drifting_timer_;
  debug->set_vehicle_drifting_timer(vehicle_drifting_timer_);

  if (vehicle_drifting_timer_ * 1 / FLAGS_safety_monitor_loop_rate >
          config_.vehicle_drifting_timer() ||
      FLAGS_vehicle_drifting_test) {
    AERROR << "vehicle drifting risk.";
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
