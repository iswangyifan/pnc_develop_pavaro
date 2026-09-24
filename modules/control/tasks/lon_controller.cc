/******************************************************************************
 * Copyright 2025 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/lon_controller.h"

#include <iostream>

#include "common/control_gflags.h"
#include "common/logger.h"
#include "common/math/linear_interpolation.h"
#include "common/math/math_utils.h"
#include "common/truck_state/truck_state_provider.h"


namespace deepway {
namespace control {

LonController::LonController(
    const pnc::TaskConfig& config,
    const std::shared_ptr<DependencyInjector>& injector) 
    : Task(config, injector) {}

LonController::~LonController() {}

bool LonController::Init(const pnc::TaskConfig& config) {
  config_ = config.lon_controller_config();

  digital_filter_station_error_ = pnc::SecondOrderLowPassFilter(FLAGS_control_period, 5);
  digital_filter_speed_error_ = pnc::SecondOrderLowPassFilter(FLAGS_control_period, 5);
  digital_filter_acc_vehicle_x_ = pnc::SecondOrderLowPassFilter(FLAGS_control_period, 5);

  station_pid_controller_.Init(config_.station_pid_conf());
  speed_pid_controller_.Init(config_.low_speed_pid_conf());

  return true;
}

void LonController::Reset() {
  digital_filter_station_error_.Reset();
  digital_filter_speed_error_.Reset();
  digital_filter_acc_vehicle_x_.Reset();
  
  a_station_blend_weight_ = 0.0;
  a_speed_blend_weight_ = 0.0;

  pre_station_error_ = 0.0;
}

bool LonController::Execute(const LocalView& local_view, ControlCommand* const cmd) {
  auto status = ComputeControlCommand(local_view, cmd);
  return status;
}

bool LonController::ComputeControlCommand(
    const LocalView& local_view,
    ControlCommand* const cmd) {
  // 获取轨迹
  trajectory_analyzer_.Update(local_view.trajectory.get());
  if (trajectory_analyzer_.trajectory_points().empty()) {
    AERROR << "planning is empty!";
    return false;
  }
  
  /* TODO: 1. 根据局部定位修正规划轨迹 */

  /* 2. 纵向误差计算 */
  double ts = FLAGS_control_period;
  double preview_time = config_.preview_window() * ts;
  if (preview_time < 0.0) {
    AERROR << "Preview time set as: " << preview_time << " less than 0";
    return false;
  }

  auto debug = cmd->mutable_debug()->mutable_mpc_sl_debug();
  ComputeLongitudinalErrors(debug);

  /* 3. 双闭环控制器 */
  // 3.1 位置环
  /* 
   * Input : station_error = s_ref - s_ego
   * output : speed_offset_
   * TODO：预瞄点位置误差效果 
  */
  double station_error_limit = config_.station_error_limit();
  double station_controller_input = debug->mpc_s_error();
  double station_error_limited = pnc::Clamp(station_controller_input,
                                     -station_error_limit * 10.0, 
                                     station_error_limit);
  
  speed_offset_ = station_pid_controller_.Control(station_error_limited, ts);
  ADEBUG << "s_error, v_offset: " << station_controller_input << ", "
         << speed_offset_;

  // 3.2 速度环
  /* 
   * Input : speed_error = v_ref - v_ego && speed_offset_
   * output : acceleration_cmd_closeloop
  */
  if (pnc::TruckStateProvider::speed() <= config_.switch_speed()) {
    speed_pid_controller_.SetPID(config_.low_speed_pid_conf());
  } else {
    speed_pid_controller_.SetPID(config_.high_speed_pid_conf());
  }

  acc_vehicle_x_ = pnc::TruckStateProvider::acceleration();
  acc_vehicle_x_ = digital_filter_acc_vehicle_x_.Filter(acc_vehicle_x_);
  // ADEBUG << "acc_vehicle_x_: " << acc_vehicle_x_;

  double speed_controller_input_limit = config_.speed_controller_input_limit();
  double speed_controller_input = speed_offset_ + debug->speed_error();
  if (pnc::TruckStateProvider::speed() <= config_.switch_speed()) {
    ADEBUG << "a_station: " << speed_offset_ * config_.low_speed_pid_conf().kp()
           << ", a_speed: "
           << debug->speed_error() * config_.low_speed_pid_conf().kp();
  } else {
    ADEBUG << "a_station: "
           << speed_offset_ * config_.high_speed_pid_conf().kp()
           << ", a_speed: "
           << debug->speed_error() * config_.high_speed_pid_conf().kp();
  }

  double speed_controller_input_limited = pnc::Clamp(speed_controller_input, 
                                                     -speed_controller_input_limit * 3.0,
                                                     speed_controller_input_limit);
  // ADEBUG << "speed_controller_input_limited: " << speed_controller_input_limited;
  double acceleration_cmd_closeloop = 
      speed_pid_controller_.Control(speed_controller_input_limited, ts);

  ADEBUG << "v_error, a_offset: " << speed_controller_input_limited << ", "
         << acceleration_cmd_closeloop;

  // TODO: 3.3 坡度补偿

  // 3.4 加速度前馈
  double acceleration_feedforward = preview_point_.a(); // 使用预瞄点的加速度
  // acceleration_feedforward = pnc::Clamp(acceleration_feedforward, 
  //                                       pre_acceleration_feedforward_ - 0.1,
  //                                       pre_acceleration_feedforward_ + 0.1);
  pre_acceleration_feedforward_ = acceleration_feedforward;

  ADEBUG << "a_ff: " << acceleration_feedforward;

  // 位置控制补偿
  double station_error = debug->mpc_s_error();
  double station_dead_threshold;
  if (local_view.trajectory->scenario_status().scenario_type() ==
        pnc::ScenarioType::PLATOON_TOLL_GATE) {
    station_dead_threshold = 0.25;
  } else {
    station_dead_threshold = 1.0;
  }
  if (fabs(station_error) <= station_dead_threshold) {
    station_error = 0.0;
  } else {
    if (station_error > 0) {
      station_error = station_error - station_dead_threshold;
    } else {
      station_error = station_error + station_dead_threshold;
    }
  }

  // const double kStation = 0.2;
  double kStation = 0.2;
  if(fabs(pnc::TruckStateProvider::speed()) < 0.3 && 
    local_view.trajectory->scenario_status().scenario_type() ==
        pnc::ScenarioType::PLATOON_TOLL_GATE && FLAGS_ctrl_enable_dec_closed_loop) {
    kStation = 0.45;
  }

  double a_staion_comp = kStation * station_error;
  ADEBUG << "a_staion_comp: " << a_staion_comp;

  double target_weight_station = 1.0;
  if (acceleration_feedforward >= 0) {
    target_weight_station = 0.0;
  } else {
    target_weight_station = 1.0;
  }

  double dt = FLAGS_control_period;
  double time_constant = 2.0;
  double alpha = dt / (time_constant + dt);

  a_station_blend_weight_ =
      a_station_blend_weight_ +
      alpha * (target_weight_station - a_station_blend_weight_);
  a_station_blend_weight_ = pnc::Clamp(a_station_blend_weight_, 0.0, 1.0);

  a_staion_comp = a_station_blend_weight_ * a_staion_comp;
  a_staion_comp = std::min(a_staion_comp, 0.0);
  ADEBUG << "a_staion_comp, a_station_blend_weight_: " << a_staion_comp << ", "
         << a_station_blend_weight_;

  // 速度控制补偿
  double speed_error = debug->speed_error();
  double kSpeed =
      (pnc::TruckStateProvider::speed() <= 40.0 / 3.6) ? 0.2 : 0.4;
  
  if (fabs(pnc::TruckStateProvider::speed()) < 0.7 && 
      local_view.trajectory->scenario_status().scenario_type() ==
        pnc::ScenarioType::PLATOON_TOLL_GATE && FLAGS_ctrl_enable_dec_closed_loop) {
    kSpeed = 0.3;
  }

  double a_speed_comp = kSpeed * speed_error;
  ADEBUG << "a_speed_comp: " << a_speed_comp;

  double target_weight_speed = 1.0;
  if (acceleration_feedforward >= 0) {
    target_weight_speed = 0.0;
  } else {
    target_weight_speed = 1.0;
  }

  a_speed_blend_weight_ = a_speed_blend_weight_ +
                          alpha * (target_weight_speed - a_speed_blend_weight_);
  a_speed_blend_weight_ = pnc::Clamp(a_speed_blend_weight_, 0.0, 1.0);

  a_speed_comp = a_speed_blend_weight_ * a_speed_comp;
  ADEBUG << "a_speed_comp, a_speed_blend_weight_: " << a_speed_comp << ", "
         << a_speed_blend_weight_;

  // 3.5 加速度总输出
  double acceleration_cmd = acceleration_cmd_closeloop +
                            acceleration_feedforward + a_staion_comp +
                            a_speed_comp;

  AINFO << "a_cmd: " << acceleration_cmd;

  injector_->set_acceleration(acceleration_cmd);
  debug->set_acceleration(acceleration_cmd);

  return true;
}

void LonController::ComputeLongitudinalErrors(MpcSlDebug* const debug) {
  double s_matched = 0.0;
  double s_dot_matched = 0.0;
  double d_matched = 0.0;
  double d_dot_matched = 0.0;

  matched_position_point_ = std::move(trajectory_analyzer_.QueryMatchedTrajectoryPoint(0.0, 0.0));
  if (FLAGS_use_utm_coordinate) {
    matched_position_point_ = std::move(trajectory_analyzer_.QueryMatchedTrajectoryPoint(
        pnc::TruckStateProvider::tractor_x(), pnc::TruckStateProvider::tractor_y()));
  }
  AINFO << "matched_position_point: " << matched_position_point_.ShortDebugString();

  trajectory_analyzer_.ToTrajectoryFrame(
      pnc::TruckStateProvider::tractor_x(),
      pnc::TruckStateProvider::tractor_y(),
      pnc::TruckStateProvider::tractor_heading(), 
      pnc::TruckStateProvider::speed(),
      matched_position_point_.path_point(), &s_matched, &s_dot_matched,
      &d_matched, &d_dot_matched
  );

  const double current_control_time = pnc::Time::NowInSeconds();
  std::pair<int, pnc::TrajectoryPoint> result;
  result = trajectory_analyzer_.QueryNearestPointByAbsoluteTime(current_control_time);
  matched_point_ = result.second;

  debug->mutable_matched_point()->CopyFrom(matched_point_);
  AINFO << "matched_point: " << matched_point_.ShortDebugString();

  double preview_time = config_.preview_window() * FLAGS_control_period;
  result = trajectory_analyzer_.QueryNearestPointByAbsoluteTime(current_control_time + preview_time);
  preview_point_ = result.second;
  AINFO << "preview_point: " << preview_point_.ShortDebugString();

  double station_error = matched_point_.path_point().s() - s_matched;
  double speed_error = matched_point_.v() - s_dot_matched;

  station_error = digital_filter_station_error_.Filter(station_error);
  speed_error = digital_filter_speed_error_.Filter(speed_error);
  station_error = pnc::Clamp(station_error, 
                             pre_station_error_ - 0.2,
                             pre_station_error_ + 0.05);
  pre_station_error_ = station_error;

  injector_->set_s_matched(s_matched);
  injector_->set_s_dot_matched(s_dot_matched);
  injector_->set_station_error(station_error);
  debug->set_s_matched(s_matched);
  debug->set_s_dot_matched(s_dot_matched);
  debug->set_mpc_s_error(station_error);
  debug->set_speed_error(speed_error);

}

}  // namespace control
}  // namespace deepway

