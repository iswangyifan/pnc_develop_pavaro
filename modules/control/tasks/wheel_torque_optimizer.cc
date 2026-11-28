/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/wheel_torque_optimizer.h"

#include <iomanip>

#include "common/control_gflags.h"
#include "common/math/math_utils.h"
#include "common/truck_state/truck_state_provider.h"
#include "math.h"

namespace deepway {
namespace control {

constexpr double GRA_ACC = 9.8;

WheelTorqueOptimizer::WheelTorqueOptimizer(
    const pnc::TaskConfig &config,
    const std::shared_ptr<DependencyInjector> &injector)
    : Task(config, injector) {}

WheelTorqueOptimizer::~WheelTorqueOptimizer() {}

bool WheelTorqueOptimizer::Init(const pnc::TaskConfig &config) {
  config_ = config.wheel_torque_optimizer_config();
  // ADEBUG << "WheelTorqueOptimizerConfig: " << config_.ShortDebugString();

  truck_param_ = pnc::TruckConfigProvider::GetConfig();

  // init filers
  InitFilters();
  InitKalmanFilter();
  if (!LoadScheduler()) {
    return false;
  }

  // ADEBUG << "init success";
  return true;
}

bool WheelTorqueOptimizer::LoadScheduler() {
  const auto &resistance_force_table = config_.resistance_force_table();
  pnc::Interpolation2D::DataType xyz1;
  for (const auto &scheduler : resistance_force_table.scheduler()) {
    xyz1.push_back(std::make_tuple(scheduler.speed_kph(), scheduler.mass_kg(),
                                   scheduler.force_n()));
  }
  resistance_force_interpolation_.reset(new pnc::Interpolation2D);
  if (!resistance_force_interpolation_->Init(xyz1)) {
    AERROR << "Fail to load resistance force table";
    return false;
  }
  return true;
}

void WheelTorqueOptimizer::InitFilters() {
  // low pass filter
  if (config_.enable_wheel_torque_filter()) {
    wheel_torque_filter_ = pnc::SecondOrderLowPassFilter(
        FLAGS_control_period, config_.wheel_torque_filter_cutoff_freq());
  }

  if (config_.enable_acceleration_filter()) {
    acceleration_filter_ = pnc::SecondOrderLowPassFilter(
        FLAGS_control_period, config_.acceleration_filter_cutoff_freq());
  }

  if (config_.enable_acceleration_mean_filter()) {
    acceleration_mean_filter_ = pnc::MeanFilter(static_cast<std::uint_fast8_t>(
        config_.acceleration_mean_filter_window()));
  }

  if (config_.enable_brake_filter()) {
    brake_filter_ = pnc::SecondOrderLowPassFilter(
        FLAGS_control_period, config_.break_filter_cutoff_freq());
  }

  if (config_.enable_pitch_angle_filter()) {
    pitch_angle_filter_ = pnc::SecondOrderLowPassFilter(
        FLAGS_control_period, config_.pitch_angle_filter_cutoff_freq());
  }
}

void WheelTorqueOptimizer::InitKalmanFilter() {
  {
    // torque kalman filter
    int n = 1;                         // Number of states
    int m = 1;                         // Number of measurements
    double dt = FLAGS_control_period;  // Time step, 0.02s
    double gamma = 1.0;                // error covariance value
    double x0 = 0;
    MatrixXd A(n, n);          // System dynamics matrix
    MatrixXd B(n, 1);          // System dynamics matrix
    MatrixXd C(m, n);          // Output matrix
    MatrixXd D(m, 1);          // Output matrix
    MatrixXd Q(n + 1, n + 1);  // Process noise covariance
    MatrixXd R(m, m);          // Measurement noise covariance
    MatrixXd P(n + 1, n + 1);  // Estimate error covariance
    A << 0;
    B << 1;
    C << 1;
    D << 0;
    Q << 5e-2, 0, 0, 2e-2;
    R << 1e-1;
    P << gamma, 0, 0, gamma;
    torque_kalman_filter_.Init(x0, dt, A, B, C, D, Q, R, P);
  }

  {
    // acc kalman filter
    int n = 1;                         // Number of states
    int m = 1;                         // Number of measurements
    double dt = FLAGS_control_period;  // Time step, 0.02s
    double gamma = 1.0;                // error covariance value
    double x0 = 0;
    MatrixXd A(n, n);          // System dynamics matrix
    MatrixXd B(n, 1);          // System dynamics matrix
    MatrixXd C(m, n);          // Output matrix
    MatrixXd D(m, 1);          // Output matrix
    MatrixXd Q(n + 1, n + 1);  // Process noise covariance
    MatrixXd R(m, m);          // Measurement noise covariance
    MatrixXd P(n + 1, n + 1);  // Estimate error covariance
    const double tau = 0.2;
    A << - 1 / tau;
    B << 1 / tau;
    C << 1;
    D << 0;
    Q << 5e-2, 0, 0, 2e-2;
    R << 1e-1;
    P << gamma, 0, 0, gamma;
    acc_kalman_filter_.Init(x0, dt, A, B, C, D, Q, R, P);
  }
}

bool WheelTorqueOptimizer::Execute(const LocalView &local_view,
                                   ControlCommand *const cmd) {
  const double task_start_time = pnc::Time::NowInMilliSeconds();

  // 根据EBS品牌区分：博世 vs 科密
  bool is_bosch_ebs = local_view.chassis_info->vehicle_body_info().black_trst_vld() || FLAGS_ctrl_enable_bosch_simple_ebs_switch || local_view.chassis_info->vehicle_body_info().kemi_or_bosch_ebs_config(); // 配置或底盘反馈为博世EBS开关

  trajectory_message_ = local_view.trajectory.get();
  trajectory_analyzer_.Update(trajectory_message_);
  auto debug = cmd->mutable_debug()->mutable_longitudinal_debug();
  debug->Clear();

  // Initialize visualization debug
  auto* vis_debug = cmd->mutable_visualization_debug();
  nv_ptr_ = vis_debug->mutable_name_value1();
  if(nv_ptr_ == nullptr) {
    AERROR << "nv_ptr_ is nullptr!";
  }

  // calculate preview point
  double current_control_time = pnc::Time::NowInSeconds();
  // ADEBUG << " matched point time11: = " << std::fixed
  //        << std::setprecision(10) << current_control_time << " s. ";
  double preview_control_time =
      current_control_time + config_.preview_window() * FLAGS_control_period;
  preview_point_ =
      trajectory_analyzer_.QueryNearestPointByAbsoluteTime(preview_control_time)
          .second;
  // ADEBUG << "preview_point_: " << preview_point_.ShortDebugString();
  debug->mutable_preview_point()->CopyFrom(preview_point_);
  // pre_current_control_time_ = current_control_time;

  double delta_a = preview_point_.a() - preview_acceleration_reference_;
  const double kEmergencyBrake = -4.0;
  const double kDeltaBrake = -0.5;
  bool is_emergency_brake = false;
  if ((preview_point_.a() < 0 && delta_a < kDeltaBrake) ||
      preview_acceleration_reference_ < kEmergencyBrake) {
    is_emergency_brake = true;
  }
  preview_speed_reference_ = preview_point_.v();
  preview_acceleration_reference_ = preview_point_.a();
  ADEBUG << "preview(v, a): " << preview_speed_reference_ << ", "
         << preview_acceleration_reference_;
  ADEBUG << "is_emergency_brake: " << is_emergency_brake;

  cmd->mutable_vehicle_body_control()->set_temporary_stop_request(
      local_view.trajectory->vehicle_body_control().temporary_stop_request());
  if (local_view.trajectory->vehicle_body_control().epb_request() ==
             pnc::EpbRequest::APPLY) {
    cmd->mutable_vehicle_body_control()->set_epb_request(
        pnc::EpbRequest::APPLY);
  } else if (last_epb_feedback_ == pnc::BrakeInfo::APPLIED &&
      local_view.chassis_info->gear_info().gearbox_actual() ==
            pnc::GearPosition::GEAR_D &&
      local_view.trajectory->vehicle_body_control().epb_request() ==
            pnc::EpbRequest::RELEASE) {
    cmd->mutable_vehicle_body_control()->set_epb_request(
        pnc::EpbRequest::RELEASE);
  }
  last_epb_feedback_ = local_view.chassis_info->brake_info().epb_status();

  ADEBUG << "planning, epb: " << local_view.trajectory->vehicle_body_control().epb_request();
  const double now = pnc::Time::NowInSeconds();
  if (local_view.trajectory->vehicle_body_control().epb_request() ==
      pnc::EpbRequest::APPLY) {
    if (planning_epb_apply_time_ <= 0.0) {
      planning_epb_apply_time_ = now;
      AINFO << "Planning EPB apply request received, start EBS timer.";
    }
  } else {
    planning_epb_apply_time_ = 0.0;
  }

  // 1. get raw acceleration
  double acceleration_cmd = injector_->acceleration();
  ADEBUG << "raw cmd after lon_controller: " << acceleration_cmd;

  // acc kalman filter
  double acc_kalman = 0.0;
  // double acc_observation = pnc::TruckStateProvider::acceleration();
  double acc_observation =
      local_view.chassis_info->vehicle_speed_info().acceleration();
  
  // 低通滤波底盘加速度，每帧更新
  if (!filtered_acc_initialized_) {
    filtered_acc_ = acc_observation;
    filtered_acc_initialized_ = true;
  }
  const double alpha = 0.3;
  filtered_acc_ = alpha * acc_observation + (1.0 - alpha) * filtered_acc_;

  if (!is_acc_observer_initialized_) {
    acc_kalman_filter_.Reset(acc_observation);
    is_acc_observer_initialized_ = true;
  } else {
    VectorXd in_acceleration(1);
    VectorXd in_acceleration_cmd(1);
    // y
    in_acceleration << acc_observation;
    // u
    in_acceleration_cmd << pre_acceleration_cmd_;
    // kalman
    double out_a =
        acc_kalman_filter_.Update(in_acceleration, in_acceleration_cmd);
    acc_kalman = out_a;
    acc_kalman = pnc::Clamp(acc_kalman, -6.0, 0.0);
  }

  double speed = pnc::TruckStateProvider::speed();
  // urgent deceleration detection
  double preview_acceleration_now =
      trajectory_analyzer_
          .QueryNearestPointByAbsoluteTime(current_control_time)
          .second.a();
  double preview_acceleration_0_2s =
      trajectory_analyzer_
          .QueryNearestPointByAbsoluteTime(current_control_time + 0.2)
          .second.a();
  double preview_acceleration_0_5s =
      trajectory_analyzer_
          .QueryNearestPointByAbsoluteTime(current_control_time + 0.6)
          .second.a();
  double preview_acceleration_1s =
      trajectory_analyzer_
          .QueryNearestPointByAbsoluteTime(current_control_time + 1.0)
          .second.a();

  // 急减工况提前识别：不等底盘反馈，基于预瞄轨迹提前施加前馈制动补偿
  // 解决前车切入时制动响应延迟导致无法及时减速的问题
  // 检测分层：当前匹配点 → 0.2s预瞄 → 0.5s/1s预瞄 → 指令跳变
  // 滞回：上一帧已进入急减则用宽松退出条件，防止阈值附近振荡
  static bool was_urgent_last_frame = false;
  bool is_urgent_deceleration = false;

  if (pnc::TruckStateProvider::speed() > 5.0 / 3.6 && acceleration_cmd < 0.0 && !is_bosch_ebs) {
    // Level 3: 远预瞄已明确急减
    bool enter_urgent = false;
    if (preview_acceleration_0_5s < -2.0 && preview_acceleration_1s < -2.0) {
      enter_urgent = true;
    }
    // Level 2: 指令跳变（规划刚更新）
    if (acceleration_cmd - previous_acceleration_cmd_ < -4.0 * FLAGS_control_period &&
        acceleration_cmd < -1.0) {
      enter_urgent = true;
    }
    if (acceleration_cmd < -2.5) {
      enter_urgent = true;
    }
    // Level 1: 近预瞄早期预警
    if (preview_acceleration_now < -1.0 &&
        preview_acceleration_0_2s < -1.5 &&
        preview_acceleration_0_5s < -2.0) {
      enter_urgent = true;
    }
    if (preview_acceleration_0_2s < -2.0) {
      enter_urgent = true;
    }
    if (preview_speed_reference_ > 0.5 &&
        preview_speed_reference_ < pnc::TruckStateProvider::speed() - 3.0 &&
        preview_acceleration_0_2s < -1.0) {
      enter_urgent = true;
    }

    if (enter_urgent) {
      is_urgent_deceleration = true;
    } else if (was_urgent_last_frame) {
      bool should_exit = false;
      // 条件1：车速已经降到很低，不再需要急减增强 
      // 条件2：实际减速度已跟上指令（acc_kalman 接近0），闭环正常
      // 条件3：加速度指令已转正（规划已切回加速）
      // 条件4：预瞄轨迹全部回升到 -1.0 以上，不再有急减需求
      if (pnc::TruckStateProvider::speed() < 3.0 / 3.6 ||
          acc_kalman > -0.3 ||
          acceleration_cmd > 0.1 ||
          (preview_acceleration_now > -1.0 &&
          preview_acceleration_0_2s > -1.0 &&
          preview_acceleration_0_5s > -1.0 &&
          preview_acceleration_1s > -1.0)) {
        should_exit = true;
      }
      if (!should_exit) {
        is_urgent_deceleration = true;  // 保持急减状态
      }
    }
  }
  was_urgent_last_frame = is_urgent_deceleration;

  double urgent_boost = 0.0;
  if (is_urgent_deceleration) {
    // 提前制动：基于预瞄点减速度 severity 计算前馈 boost
    // 预瞄越急，提前推越多，不等底盘反馈
    // 同时参考 acc_kalman 做自适应上限：底盘已经滞后严重时允许更大 boost
    double preview_decel =
        std::min(preview_acceleration_0_5s, preview_acceleration_1s);
    double base_boost = preview_decel * 0.6;  // 如 preview=-3.0 → base=-1.2
    double max_allowed = pnc::Clamp(acc_kalman * 1.2, -3.5, -0.5);
    urgent_boost = pnc::Clamp(base_boost, max_allowed, -0.3);
    acceleration_cmd = acceleration_cmd + urgent_boost;
    is_emergency_brake = true;
  }
  ADEBUG << "wheel_torque_optimizer:"
           << "is_urgent_deceleration = " << is_urgent_deceleration
           << "is_emergency_brake = " << is_emergency_brake
           << "acc_kalman =" << acc_kalman
           << "boost = " << urgent_boost
           << "cmd_after = " << acceleration_cmd
           << "preview_now = " << preview_acceleration_now
           << "preview_0.2s = " << preview_acceleration_0_2s
           << "preview_0.5s = " << preview_acceleration_0_5s
           << "preview_1s = " << preview_acceleration_1s
           << "preview_speed_ref = " << preview_speed_reference_;

  // a_kalman = a_actrual - a_cmd，if a_kalman < 0，then a_actrual < a_cmd
  // 制动响应不足补偿：急减工况已提前加过 adaptive boost，不再重复叠加 acc_kalman
  bool is_brake_compensation = false;
  if (pnc::TruckStateProvider::speed() > 0.3 && acceleration_cmd < 0.0 &&
      acc_kalman < -0.5 && !is_bosch_ebs && !is_decel_feedback_enabled) {
    is_brake_compensation = true;
    // cmd->mutable_debug()->mutable_longitudinal_debug()->set_acc_after_phase_one(true);
    // cmd->mutable_debug()->mutable_longitudinal_debug()->set_acc_after_phase_two(acc_kalman);

    ADEBUG << "a_actrual, a_cmd: " << pnc::TruckStateProvider::acceleration()
           << ", " << pre_acceleration_cmd_;
    ADEBUG << "减速度响应不足，进行补偿: " << acc_kalman << " m/s2";

    // 常规工况：叠加 kalman 残差作为补偿
    if (!is_urgent_deceleration) {
      acceleration_cmd = acceleration_cmd + acc_kalman;
    }
    // 急减工况：前馈 boost 已在上方施加，此处跳过 acc_kalman 叠加
    // 但保留 EPB 逻辑——严重响应不足时仍需 EPB 辅助制动
    if (acc_kalman < -2.0) {
      ADEBUG << "减速度大于-2m/s2, 使用EPB额外制动";
      epb_request_ = pnc::EpbRequest::APPLY;
    } else if (acc_kalman < -1.0 && epb_request_ == pnc::EpbRequest::APPLY) {
      epb_request_ = pnc::EpbRequest::APPLY;
    } else {
      epb_request_ =
          local_view.trajectory->vehicle_body_control().epb_request();
    }
    ADEBUG << "减速度不足, epb: " << epb_request_;
    cmd->mutable_vehicle_body_control()->set_epb_request(epb_request_);
  }
  ADEBUG << "final epb: " << cmd->vehicle_body_control().epb_request();

  cmd->mutable_debug()->mutable_longitudinal_debug()->set_acc_after_phase_one(is_urgent_deceleration ? 2 : is_brake_compensation ? 1 : 0);
  cmd->mutable_debug()->mutable_longitudinal_debug()->set_acc_after_phase_two(is_urgent_deceleration ? urgent_boost : is_brake_compensation ? acc_kalman : 0);

  // 2. judge enter full stop or not
  CalculateCommandByPathRemain(debug, &acceleration_cmd);
  // ADEBUG << "after PathRemain:"
  //        << acceleration_cmd;
  debug->set_acc_after_path_remain(acceleration_cmd);

  // 3. acceleration physics limit
  acceleration_cmd = pnc::Clamp(
      acceleration_cmd, pnc::TruckStateProvider::GetMaxDeceleration(),
      pnc::TruckStateProvider::GetMaxAcceleration());
  ADEBUG << "max acc limit: " << pnc::TruckStateProvider::GetMaxAcceleration();
  ADEBUG << "cmd after physics limit: " << acceleration_cmd;
  debug->set_acc_after_clamp(acceleration_cmd);

  // 4. vehicle stop logic
  acceleration_cmd_kinematic_ = -std::fabs(pnc::TruckStateProvider::speed() *
                                           pnc::TruckStateProvider::speed() /
                                           (2 * std::max(path_remain_, 1.0)));
  debug->set_acc_kinematic(acceleration_cmd_kinematic_);

  acceleration_cmd_kinematic_ =
      pnc::Clamp(acceleration_cmd_kinematic_, -2.5, 0.0);
  ADEBUG << "acceleration_cmd_kinematic_: " << acceleration_cmd_kinematic_
         << ", path_remain_: " << path_remain_;
  debug->set_acc_kinematic_after_clamp(acceleration_cmd_kinematic_);

  const double veh_mass = injector_->vehicle_mass();
  ADEBUG << "veh_mass: " << veh_mass;
  double phase_one_path_threshold = 0.0;
  double phase_two_path_threshold = 0.0;
  double phase_three_path_threshold = 0.0;
  double phase_one_decelerate = 0.0;
  double phase_two_decelerate = 0.0;
  double phase_three_decelerate = 0.0;
  if (veh_mass > 12000 && veh_mass < 19500) {
    phase_one_path_threshold = config_.phase_one_path_threshold();
    phase_two_path_threshold = config_.phase_two_path_threshold();
    phase_three_path_threshold = config_.phase_three_path_threshold();
    phase_one_decelerate = config_.phase_one_decelerate();
    phase_two_decelerate = config_.phase_two_decelerate();
    phase_three_decelerate = config_.phase_three_decelerate();
  } else if (veh_mass > 33000) {
    phase_one_path_threshold = config_.phase_one_path_threshold_for_full();
    phase_two_path_threshold = config_.phase_two_path_threshold_for_full();
    phase_three_path_threshold = config_.phase_three_path_threshold_for_full();
    phase_one_decelerate = config_.phase_one_dec_for_full();
    phase_two_decelerate = config_.phase_two_dec_for_full();
    phase_three_decelerate = config_.phase_three_dec_for_full();
  }

  // 蠕行会下发-0.2，顿挫
  // if (pnc::TruckStateProvider::speed() > 0.01 &&
  //     path_remain_ < phase_one_path_threshold) {
  //   acceleration_cmd = std::min(acceleration_cmd, acceleration_cmd_kinematic_);
  //   debug->set_acc_after_phase_one(acceleration_cmd);
  //   ADEBUG << "enter phase_one_path_threshold, acc: " << acceleration_cmd;
  //   if (acceleration_cmd > -0.01) {
  //     acceleration_cmd = -0.2;
  //   }
  // }

  // 蠕行下发-1，顿挫
  // if (path_remain_ < phase_two_path_threshold) {
  //   acceleration_cmd = std::min(phase_two_decelerate, acceleration_cmd);
  //   debug->set_acc_after_phase_two(acceleration_cmd);
  //   ADEBUG << "enter phase_two_path_threshold, acc: " << acceleration_cmd;
  // }

  // 蠕行下发-1.6，顿挫
  // // if the vehicle pass stop point, take more brake
  // if (path_remain_ < phase_three_path_threshold) {
  //   acceleration_cmd = std::min(acceleration_cmd, phase_three_decelerate);
  //   debug->set_acc_after_phase_three(acceleration_cmd);
  //   ADEBUG << "enter phase_three_path_threshold, acc: " << acceleration_cmd;
  // }
  
  // !!!Maintain a safe distance to the leader vehicle
  ADEBUG << "scenario_type: "
         << trajectory_message_->scenario_status().scenario_type()
         << ", preview_acceleration_reference_: " << preview_acceleration_reference_
         << ", preview_speed_reference_: " << preview_speed_reference_
         << ", speed_difference: " 
         << trajectory_message_->platooning_status()
                .join_platoon_status()
                .speed_difference()
         << ", front_bumper_distance: "
         << trajectory_message_->platooning_status()
                .join_platoon_status()
                .front_bumper_distance();
  if (trajectory_message_->scenario_status().scenario_type() ==
      pnc::ScenarioType::PLATOON) {
    if (preview_acceleration_reference_ < 0.0 &&
        preview_speed_reference_ < 8.0 / 3.6 &&
        pnc::TruckStateProvider::speed() > 0.5 &&
        trajectory_message_->has_platooning_status() &&
        trajectory_message_->platooning_status()
                .join_platoon_status()
                .front_bumper_distance() < 4.0 && 
        trajectory_message_->platooning_status()
                .join_platoon_status()
                .speed_difference() <= -2.0) {
      ADEBUG << "Too close to leader vehicle";
      acceleration_cmd = std::min(-1.6, acceleration_cmd);
    }
  }

  // 急减工况二次确认：前馈补偿已在 acc_kalman 块提前施加，
  // 此处仅标记紧急制动以影响 jerk 限制，不再重复叠加 boost
  if (is_urgent_deceleration) {
    is_emergency_brake = true;
  }

  if (is_emergency_brake) {
    if (!emergency_brake_active_) {
      emergency_brake_active_ = true;
      emergency_brake_start_time_ = current_control_time;
    }
  } else {
    emergency_brake_active_ = false;
    emergency_brake_start_time_ = 0.0;
  }

  // 5. acceleration rate limit
  if (!is_emergency_brake) {
    if (previous_acceleration_cmd_ > 0.0) {
      acceleration_cmd = pnc::Clamp(
          acceleration_cmd,
          previous_acceleration_cmd_ -
              config_.vehicle_jerk_limit() * FLAGS_control_period,
          previous_acceleration_cmd_ +
              config_.vehicle_jerk_limit() * FLAGS_control_period);
    } else {
      pnc::Clamp(acceleration_cmd,
                 previous_acceleration_cmd_ -
                     config_.vehicle_jerk_limit() * FLAGS_control_period,
                 previous_acceleration_cmd_ +
                     config_.vehicle_jerk_limit() * FLAGS_control_period);
    }
  } else {
    const double kEmergencyJerk = 20.0;
    acceleration_cmd = pnc::Clamp(
        acceleration_cmd,
        previous_acceleration_cmd_ - kEmergencyJerk * FLAGS_control_period,
        previous_acceleration_cmd_ + 0.5 * kEmergencyJerk * FLAGS_control_period);
  }

  ADEBUG << "cmd after rate limit: " << acceleration_cmd
         << ", previous_acceleration_cmd_: " << previous_acceleration_cmd_;
  previous_acceleration_cmd_ = acceleration_cmd;
  debug->set_acc_after_limited_rate(acceleration_cmd);

  if (config_.enable_acceleration_filter() && !is_emergency_brake) {
    acceleration_cmd = acceleration_filter_.Filter(acceleration_cmd);
    debug->set_acc_after_low_pass_filter(acceleration_cmd);
    ADEBUG << "cmd after second low pass filter: " << acceleration_cmd;
  }

  if (config_.enable_acceleration_mean_filter() && !is_emergency_brake) {
    acceleration_cmd = acceleration_mean_filter_.Update(acceleration_cmd);
    debug->set_acc_after_mean_filter(acceleration_cmd);
    ADEBUG << "cmd after mean filter: " << acceleration_cmd;
  }
  
  // limit second start
  double limit_second_start = 6.0;
  const int stop_index = trajectory_message_->trajectory_point_size() - 1;
  bool standstill_brake =
      trajectory_message_->vehicle_body_control().temporary_stop_request();
  limit_second_start = std::min(
      config_.limit_second_start_threshold(),
      std::fabs(trajectory_message_->trajectory_point(stop_index).v()) * 2 +
          8.0);
  // if (trajectory_message_->trajectory_point(stop_index).v() < 1.2) {
  //   if (path_remain_ <= limit_second_start &&
  //   pnc::TruckStateProvider::speed() < 0.1 && previous_acceleration_cmd_ <
  //   0.01) {
  //     acceleration_cmd = -1.0;
  //     // debug->set_acc_after_phase_two(acceleration_cmd);
  //     // ADEBUG << "enter phase_two_path_threshold, acc: " <<
  //     acceleration_cmd;
  //   }
  // }
  // if ((path_remain_ <= limit_second_start &&
  //      pnc::TruckStateProvider::speed() < 0.5 &&
  //      previous_acceleration_cmd_ < 0.01) ||
  //     (pnc::TruckStateProvider::speed() < 0.2 &&
  //      trajectory_message_->trajectory_point(stop_index).v() < 0.2) ||
  //     (pnc::TruckStateProvider::speed() < 0.5 && standstill_brake)) {
  //   acceleration_cmd = -1.0;
  //   // debug->set_acc_after_phase_two(acceleration_cmd);
  //   // ADEBUG << "enter phase_two_path_threshold, acc: " << acceleration_cmd;
  // }
  // ADEBUG << "stop_index v: "
  //        << trajectory_message_->trajectory_point(stop_index).v();
  // ADEBUG << "standstill_brake: " << standstill_brake;
  // ADEBUG << "limit_second_start: " << limit_second_start;
  // ADEBUG << "path_remain_: " << path_remain_;

  // 考虑执行器延时：使用延时后的历史指令与当前实际加速度对比，避免过补偿和振荡
  double actuator_delay = FLAGS_ctrl_dec_closed_loop_actuator_delay;
  size_t delay_steps = static_cast<size_t>(std::max(1.0, actuator_delay / FLAGS_control_period));
  size_t max_history_size = delay_steps + 5; 
  accel_cmd_history_.push_back(acceleration_cmd);
  while (accel_cmd_history_.size() > max_history_size) {
    accel_cmd_history_.pop_front();
  }

  // 减速度闭环控制：基于实际减速度与指令减速度的偏差进行PI补偿
  // 低速、小减速度下电制动和EBS制动响应不足，导致车辆减速度小于指令减速度，出现制动不足的情况
  if (FLAGS_ctrl_enable_dec_closed_loop && 
      pnc::TruckStateProvider::speed() >= -0.1 && 
      pnc::TruckStateProvider::speed() < 1.5 &&   // 2.0
      acceleration_cmd < 0.2 &&
      !is_bosch_ebs && 
      // trajectory_message_->scenario_status().scenario_type() == pnc::ScenarioType::PLATOON_TOLL_GATE && 
      !is_in_lane_break_hold_mode_) {

    is_decel_feedback_enabled = true;
    double decel_compensation = 0.0;

    // 使用延时后的历史指令计算误差，而非当前指令
    double delayed_cmd = acceleration_cmd;
    if (accel_cmd_history_.size() > delay_steps) {
      size_t delayed_index = accel_cmd_history_.size() - 1 - delay_steps;
      delayed_cmd = accel_cmd_history_[delayed_index];
    }

    double decel_error = delayed_cmd - filtered_acc_;  // 负值=制动不足
    if (std::fabs(decel_error) < 0.08) {
      decel_error = 0.0;
    }

    double decel_error_kalman = acc_kalman;
    double dt = FLAGS_control_period;
    
    // 积分项累积
    decel_error_integral_ += decel_error * dt;
    decel_error_integral_ = pnc::Clamp(decel_error_integral_, -1.5, 1.5);

    // PI 控制
    double kp = 0.5;
    double ki = 0.4;
    if (pnc::TruckStateProvider::speed() < 0.5) {
      kp = 0.66;
      ki = 0.66;
    }

    decel_compensation = kp * decel_error + ki * decel_error_integral_;
    
    decel_compensation = pnc::Clamp(decel_compensation, -1.4, 0.1);
    
    acceleration_cmd = acceleration_cmd + decel_compensation;
    
    ADEBUG << "[DecelFeedback] delay_steps=" << delay_steps
           << ", delayed_cmd=" << delayed_cmd
           << ", error=" << decel_error 
           << ", integral=" << decel_error_integral_
           << ", compensation=" << decel_compensation
           << ", cmd_after=" << acceleration_cmd;
    // cmd->mutable_debug()->mutable_longitudinal_debug()->set_acc_after_phase_one(decel_error);
    // cmd->mutable_debug()->mutable_longitudinal_debug()->set_acc_after_phase_two(decel_error_kalman);
    cmd->mutable_debug()->mutable_longitudinal_debug()->set_acc_after_phase_three(decel_compensation);
  } else {
    is_decel_feedback_enabled = false;
    decel_error_integral_ = 0.0;
    if (trajectory_message_->scenario_status().scenario_type() !=
        pnc::ScenarioType::PLATOON_TOLL_GATE) {
      accel_cmd_history_.clear();
    }
  }

  if (trajectory_message_->replan_reason() == "lane_break" &&
      trajectory_message_->is_replan() &&
      (stop_point_distance_remaining_ < 0.3 || (stop_point_distance_remaining_ < 1.3 && trajectory_message_->scenario_status().scenario_type() == pnc::ScenarioType::PLATOON_TOLL_GATE))) {
    is_in_lane_break_hold_mode_ = true;

    if (pnc::TruckStateProvider::speed() < 0.3) {
      acceleration_cmd = -2.0;
    } else if (pnc::TruckStateProvider::speed() < 0.5) {
      acceleration_cmd = -1.0;
    }

    ADEBUG << "LaneBreak Logic: Applying brake with acc_cmd: "
           << acceleration_cmd;
  }

  ADEBUG << "replan_reason: "
         << trajectory_message_->replan_reason();
  ADEBUG << "is_replan: " << trajectory_message_->is_replan();
  ADEBUG << "speed: " << pnc::TruckStateProvider::speed();

  //   if (path_remain_ < -1.5) {
  //     acceleration_cmd = std::min(acceleration_cmd, -2.0);
  //     debug->set_acc_after_min_fixed_value(acceleration_cmd);
  //     ADEBUG << "path_remain_ < -1 acc: " << acceleration_cmd;
  //   }

  // 8. 定点停车逻辑（收费站使用）
  // 参考终点精准停车逻辑：前馈运动学 + 速度误差反馈
  double acceleration_cmd_for_stop_point = acceleration_cmd;
  if (FLAGS_ctrl_enable_point_stop_logic &&
      trajectory_message_->scenario_status().scenario_type() ==
          pnc::ScenarioType::PLATOON_TOLL_GATE
          // is_bosch_ebs
      ) {
    min_stop_distance_ = trajectory_message_->min_stop_distance();                   // 收费站规划发过来的停车点距离，-1为无效值
    stop_point_distance_remaining_ = trajectory_message_->min_stop_distance() - 0.96; // 收费站偏移距离，需根据实车数据修改，停止墙距收费站窗口偏移距离
    double planning_latency = pnc::Time::NowInMilliSeconds() -
                              trajectory_message_->header().timestamp_sec() * 1000.0;
    stop_point_distance_remaining_ -= pnc::TruckStateProvider::speed() * planning_latency / 1000.0;
    double tar_speed = 0.0;
    
    bool is_stop_point_valid = false;
    if (min_stop_distance_ >= 0.0) {  // 规划发过来的信号>=0.0为有效值，-1为无效值
      theshold_switching_stop_point_++;
      if (theshold_switching_stop_point_ > 101) {
        theshold_switching_stop_point_ = 101;
      }
    } else {
      theshold_switching_stop_point_ = 0;
    }
    if (theshold_switching_stop_point_ > 100) {
      is_stop_point_valid = true;
    }
    ADEBUG << "Stop Point Logic: stop_point_distance_remaining=" << stop_point_distance_remaining_
           << ", planning_latency=" << planning_latency << " ms, speed=" << pnc::TruckStateProvider::speed();

    if(is_stop_point_valid && preview_acceleration_reference_ < 0.1) {  // 预瞄点加速度小于0.1，才进行定点停车逻辑；防止起步被锁死 L4-36660
      const double ego_speed = pnc::TruckStateProvider::speed();

      if (stop_point_distance_remaining_ > 0.30) {
        double acc_exp = -(ego_speed * ego_speed) / (2.0 * stop_point_distance_remaining_);
        acc_exp = pnc::Clamp(acc_exp, -2.0, 0.0);

        tar_speed = ego_speed + acc_exp * FLAGS_control_period;
        tar_speed = pnc::Clamp(tar_speed, 0.0, ego_speed);

        double speed_err = tar_speed - ego_speed;
        acceleration_cmd_for_stop_point = 6.0 * speed_err + acc_exp;
        acceleration_cmd_for_stop_point = pnc::Clamp(acceleration_cmd_for_stop_point, -4.0, 0.0);
        // acceleration_cmd_for_stop_point = std::min(acceleration_cmd_for_stop_point, acceleration_cmd);

        ADEBUG << "Stop Point Logic: approaching, dist=" << stop_point_distance_remaining_
               << ", speed=" << ego_speed << ", acc_exp=" << acc_exp
               << ", tar_speed=" << tar_speed << ", cmd=" << acceleration_cmd_for_stop_point;
      } else if (stop_point_distance_remaining_ <= 0.30) {
        if (ego_speed < 0.2) {
          acceleration_cmd_for_stop_point = -2.5;
          ADEBUG << "Stop Point Logic: stopped, dist=" << stop_point_distance_remaining_
                << ", speed=" << ego_speed << ", apply hold brake";
        } else {
          acceleration_cmd_for_stop_point += -0.9;
        }
      }
      if(acceleration_cmd_for_stop_point > -0.1 && acceleration_cmd > -0.1) {   // 防止车辆只能制动，无法提速，导致车辆在较远的地方停车
        acceleration_cmd_for_stop_point = acceleration_cmd;
      }
      cmd->mutable_debug()->mutable_longitudinal_debug()->set_acc_after_phase_one(tar_speed);
      cmd->mutable_debug()->mutable_longitudinal_debug()->set_acc_after_phase_two(acceleration_cmd_for_stop_point);
    } 
    if (stop_point_distance_remaining_ <= 0.0 && 
      // pnc::TruckStateProvider::speed() < 0.3 &&
      is_stop_point_valid) {
      acceleration_cmd_for_stop_point = std::min(acceleration_cmd_for_stop_point, -2.8);
      ADEBUG << "Stop Point Logic: adjusting brake, dist=" << min_stop_distance_ << ", cmd=" << acceleration_cmd_for_stop_point;
      if (stop_point_distance_remaining_ < -0.1) {
        acceleration_cmd_for_stop_point = acceleration_cmd_for_stop_point + stop_point_distance_remaining_; // min_stop_distance < 1.5时，stop_point_distance_remaining为负值，增加制动
      } 
    }
    // Never brake less than trajectory tracking asks (L4-47429)
    acceleration_cmd = std::min(acceleration_cmd, acceleration_cmd_for_stop_point);
  }
  // 定点停车逻辑（非收费站）
  double acc_old = acceleration_cmd;
  double front_bumper_distance = trajectory_message_->platooning_status().join_platoon_status().front_bumper_distance(); // 前车保险杠距离
  double stop_distance_safety_remain = front_bumper_distance - 4.5;  
  double acceleration_cmd_for_front_bumper = 0.0;                                                   // 剩余安全可行驶距离，单位米
  // 判断规划意图：综合速度差和多帧预瞄点判断起步/停车状态，避免起步时误触发
  // 1. speed_difference < 0: 本车比前车快（正在接近），典型的停车/减速场景
  double speed_difference = trajectory_message_->platooning_status().join_platoon_status().speed_difference();
  bool is_closing_to_leader = (speed_difference <= -0.5);
  // 2. 检查未来1秒内多个预瞄点：如果轨迹持续低速/低加速度，确认是停车趋势而非起步加速
  bool is_future_stop_trend = true;
  const int kNumCheckPoints = 10;  // 检查未来10个预瞄点，间隔0.2s，总计2秒
  for (int i = 1; i <= kNumCheckPoints && is_future_stop_trend; ++i) {
    double check_time = current_control_time + (config_.preview_window() + i * 10) * FLAGS_control_period;
    auto check_point = trajectory_analyzer_.QueryNearestPointByAbsoluteTime(check_time).second;
    if (check_point.a() > 0.1 || check_point.v() > 3.0) {
      is_future_stop_trend = false;
    }
  }
  // 3. 判断前车是否静止：leader_speed = ego_speed + speed_difference
  //    speed_difference = v_leader - v_ego，仅当前车接近静止时才认为需要定点停车
  double leader_speed = pnc::TruckStateProvider::speed() + speed_difference / 3.6;  // km/h to m/s

  bool is_leader_stopped = (leader_speed < 0.35);
  bool is_planning_stop_intent = (is_closing_to_leader || is_future_stop_trend) && is_leader_stopped;
  if (trajectory_message_->scenario_status().scenario_type() != pnc::ScenarioType::PLATOON_TOLL_GATE &&
      front_bumper_distance > 1.0 && 
      front_bumper_distance < 6.5 &&
      acceleration_cmd < -0.2 && 
      abs(preview_point_.path_point().kappa()) < 0.01 && 
      pnc::TruckStateProvider::speed() < 3.0 &&
      path_remain_ < 4.5 &&
      is_planning_stop_intent) {
    if (stop_distance_safety_remain > 0.0) {
      double acc_exp = -(pnc::TruckStateProvider::speed() * pnc::TruckStateProvider::speed()) / (2.0 * stop_distance_safety_remain);
      acc_exp = pnc::Clamp(acc_exp, -4.0, 0.0);
      double tar_speed = pnc::TruckStateProvider::speed() + acc_exp * FLAGS_control_period;
      tar_speed = pnc::Clamp(tar_speed, 0.0, pnc::TruckStateProvider::speed());
      double speed_err = tar_speed - pnc::TruckStateProvider::speed();
      acceleration_cmd_for_front_bumper = 6.0 * speed_err + acc_exp;
      acceleration_cmd_for_front_bumper = pnc::Clamp(acceleration_cmd_for_front_bumper, -5.0, 0.0);
    } else {
      acceleration_cmd_for_front_bumper = -1.5 + stop_distance_safety_remain * 0.5;
    }
    acceleration_cmd = std::min(acceleration_cmd, acceleration_cmd_for_front_bumper);
    cmd->mutable_debug()->mutable_longitudinal_debug()->set_acc_after_phase_one(is_planning_stop_intent);
    cmd->mutable_debug()->mutable_longitudinal_debug()->set_acc_after_phase_two(acceleration_cmd_for_front_bumper);
  }
  ADEBUG << "wheel_torque_optimizer:"
         << "front_bumper_distance = " << front_bumper_distance
         << "stop_distance_safety_remain = " << stop_distance_safety_remain
         << "acceleration_cmd_for_front_bumper = " << acceleration_cmd_for_front_bumper
         << "acceleration_cmd = " << acc_old
         << "is_planning_stop_intent = " << is_planning_stop_intent
         << "is_closing_to_leader = " << is_closing_to_leader
         << "is_future_stop_trend = " << is_future_stop_trend
         << "is_leader_stopped = " << is_leader_stopped
         << "leader_speed = " << leader_speed
         << "speed_difference = " << speed_difference
         << "preview_acceleration_reference_ = " << preview_acceleration_reference_
         << "preview_speed_reference_ = " << preview_speed_reference_;

  // 6. vice longitudinal dynamics
  double wheel_torque_cmd = InverseLongitudinalModel(debug, local_view, acceleration_cmd);
  double acceleration_cmd_for_torque = acceleration_cmd;
  bool recalculate_wheel_torque = false;

  // 上下坡跟停逻辑
  const bool was_in_lane_break_hold_mode = is_in_lane_break_hold_mode_;
  if (local_view.chassis_info->vehicle_body_info().hnp_work_status() ==
      pnc::HNPStatus::HNP_CONTROL) {
    double wheel_torque_cmd_standstill_ = wheel_torque_cmd;
    // 起步阶段防抖：退出坡停后短时间内只拦截预览加速度在 0 附近的"假进入"
    // （起步轨迹加速度爬坡阶段的抖动），不拦截规划确实请求制动的情况。
    // 预瞄加速度 ≤ -0.2 表示真制动意图，退出 debounce 窗口直接放行。
    constexpr double kSlopeStopReentryDebounce = 2.0;
    const bool in_debounce_window =
        (pnc::Time::NowInSeconds() - slope_stop_exit_time_ < kSlopeStopReentryDebounce);
    if (pnc::TruckStateProvider::speed() < 0.3 && 
        (preview_acceleration_reference_ <= 0.05 || preview_speed_reference_ <= 0.3) &&
        trajectory_message_->scenario_status().scenario_type() !=
        pnc::ScenarioType::PLATOON_TOLL_GATE &&
        !(in_debounce_window && acceleration_cmd > -0.2)) {
      wheel_torque_cmd_standstill_ = 0.0;
      is_in_lane_break_hold_mode_ = true;
      acceleration_cmd = std::min(acceleration_cmd, -2.0);
      acceleration_cmd = std::max(-2.0,
          previous_acceleration_cmd2_ - config_.vehicle_jerk_limit() * FLAGS_control_period);
      cmd->set_standstill_brake(true);
      cmd->mutable_vehicle_body_control()->set_temporary_stop_request(true);
      ADEBUG << "STOP Logic: Triggered, entering hold mode.";
    } else if (trajectory_message_->scenario_status().scenario_type() ==
               pnc::ScenarioType::PLATOON_TOLL_GATE &&
               pnc::TruckStateProvider::speed() <= 0.05) {
      wheel_torque_cmd_standstill_ = 0.0;
      is_in_lane_break_hold_mode_ = true;
      acceleration_cmd = std::min(acceleration_cmd, -2.0);
      cmd->set_standstill_brake(true);
      cmd->mutable_vehicle_body_control()->set_temporary_stop_request(true);
      ADEBUG << "STOP Logic: Triggered, entering hold mode.";
    }
    cmd->mutable_debug()->mutable_longitudinal_debug()->set_acc_after_phase_three(acceleration_cmd);  // 用来排查保持坡停逻辑，但是减速度请求为0问题
    
    // 规划请求EPB,control逻辑：
    // 规划EPB施加后3s内保持EBS请求，3s后且反馈EPB拉起状态时解除EBS请求；
    // 规划请求EPB释放后，如果处于坡停状态，重新请求EBS制动，直到退出坡停状态
    constexpr double kPlanningEpbEbsCancelDelay = 3.0;
    const bool planning_epb_cancel_ebs =
      planning_epb_apply_time_ > 0.1 &&
      pnc::Time::NowInSeconds() - planning_epb_apply_time_ >= kPlanningEpbEbsCancelDelay &&
      local_view.chassis_info->brake_info().epb_status() == pnc::BrakeInfo::APPLIED;

    if (is_in_lane_break_hold_mode_ && planning_epb_cancel_ebs) {
      acceleration_cmd = 0;
    } else if (is_in_lane_break_hold_mode_ && 
               local_view.trajectory->vehicle_body_control().epb_request() != 
               pnc::EpbRequest::APPLY) {
      acceleration_cmd = std::min(acceleration_cmd, -2.0);
    }
    // 退出保持别拿 wheel_torque_cmd 判：里面的扭矩观测器每帧在复位值(静阻力)和
    // 收敛值(≈0)之间跳，光这一项就有 ±1400N·m，比阈值还大，保持模式会逐帧通断，
    // 下发加速度在 -2 和 -0.0x 之间抖。改用滤波后的期望加速度判是否要起步，
    // 0.1 是观测器收敛时原扭矩阈值的等价值，下坡和平路至少0.1 m/s²，坡度补偿后，0.1 m/s² 仍然是一个安全的阈值。
    double vehicle_pitch_angle =
      pnc::Clamp(pnc::TruckStateProvider::pitch(), -0.05, 0.05);
    vehicle_pitch_angle = pitch_angle_filter_.Filter(vehicle_pitch_angle);
    double kExitHoldModeAcc = 0.1 + pnc::Clamp(-GRA_ACC * std::sin(vehicle_pitch_angle), 0.0, 0.5);
    // 预瞄点速度滞回：上升沿需超过上阈值，下降沿需低于下阈值，避免速度在阈值附近抖动导致频繁切换
    const double kSpeedExitHoldUpper = 0.10;
    const double kSpeedExitHoldLower = 0.05;
    if (preview_speed_reference_ > kSpeedExitHoldUpper) {
      speed_exit_hold_condition_ = true;
    } else if (preview_speed_reference_ < kSpeedExitHoldLower) {
      speed_exit_hold_condition_ = false;
    }
    if (is_in_lane_break_hold_mode_ &&
        acceleration_cmd_for_torque > kExitHoldModeAcc &&
        speed_exit_hold_condition_) {
      if (trajectory_message_->replan_reason() == "lane_break" &&
          trajectory_message_->is_replan()) {
        ADEBUG << "LaneBreak Logic: keep hold mode.";
      } else {
        is_in_lane_break_hold_mode_ = false;
        acceleration_cmd = acceleration_cmd_for_torque;
        wheel_torque_cmd_standstill_ = wheel_torque_cmd;
        cmd->set_standstill_brake(false);
        cmd->mutable_vehicle_body_control()->set_temporary_stop_request(false);
      }
      ADEBUG << "LaneBreak Logic: wheel_torque start, exiting hold mode.";
    }
    wheel_torque_cmd = wheel_torque_cmd_standstill_;
  }

  // control自主请求EPB逻辑：
  // 坡停逻辑，保持坡停模式下，超过90s后，EPB请求施加，施加后3s内保持EBS施加状态，3s后解除EBS施加状态
  // 退出坡停状态后，继续增加轮扭矩，同时释放EPB
  if (!was_in_lane_break_hold_mode && is_in_lane_break_hold_mode_) {
    slope_stop_enter_time_ = pnc::Time::NowInSeconds();
    // 仅在 EPB 未被控制自主拉起时重置，避免起步阶段频繁切换 hold 模式导致
    // 待释放标记被清零，造成 EPB 无法由控制侧解除。
    if (!slope_stop_epb_release_pending_) {
      slope_stop_epb_applied_ = false;
      slope_stop_epb_release_pending_ = false;
      slope_stop_epb_feedback_time_ = 0.0;
      slope_stop_epb_hold_active_ = false;
    }
    AINFO << "Slope stop logic entered, start EPB timer, release_pending: "
          << slope_stop_epb_release_pending_;
  }

  constexpr double kSlopeStopEpbApplyDelay = 90.0;
  if (is_in_lane_break_hold_mode_ && slope_stop_enter_time_ > 0.0 &&
      pnc::Time::NowInSeconds() - slope_stop_enter_time_ >=
          kSlopeStopEpbApplyDelay) {
    cmd->mutable_vehicle_body_control()->set_epb_request(
        pnc::EpbRequest::APPLY);
    const bool epb_is_applied =
        local_view.chassis_info->brake_info().has_epb_status() &&
        local_view.chassis_info->brake_info().epb_status() ==
            pnc::BrakeInfo::APPLIED;
    const double now = pnc::Time::NowInSeconds();

    if (epb_is_applied) {
      if (slope_stop_epb_feedback_time_ <= 0.0) {
        slope_stop_epb_feedback_time_ = now;
        AINFO << "EPB applied feedback received, start 3 second hold timer.";
      } else if (now - slope_stop_epb_feedback_time_ >= 3.0) {
        slope_stop_epb_hold_active_ = true;
      }
    } else {
      slope_stop_epb_feedback_time_ = 0.0;
      slope_stop_epb_hold_active_ = false;
    }
    if (!slope_stop_epb_applied_) {
      slope_stop_epb_applied_ = true;
    }
    if (slope_stop_epb_hold_active_) {
      acceleration_cmd = 0.0;
      wheel_torque_cmd = 0.0;
      ADEBUG << "Slope stop logic: EPB hold active, override acceleration to 0.";
    }
  }

  if (was_in_lane_break_hold_mode && !is_in_lane_break_hold_mode_) {
    // 退出坡停 hold 模式。如果控制自主拉过 EPB，始终保持 release_pending
    // 标记，等待档位变为 D 后再通过下方释放循环完成带坡道补偿的释放。
    // 使用 ||= 语义防止起步阶段 hold 频繁切换导致 release_pending 被清零。
    slope_stop_epb_release_pending_ =
        slope_stop_epb_release_pending_ || slope_stop_epb_applied_;
    slope_stop_epb_applied_ = false;
    if (!slope_stop_epb_release_pending_) {
      slope_stop_enter_time_ = 0.0;
    }
    // 记录退出时刻，用于起步阶段防抖：退出后一段时间内禁止重新进入坡停，
    slope_stop_exit_time_ = pnc::Time::NowInSeconds();
    AINFO << "Slope stop logic exited, request EPB release. "
          << "Exit time recorded for debounce: " << slope_stop_exit_time_;
  }

  if (slope_stop_epb_release_pending_) {
    // 仅在档位为 D 档时才实际下发 RELEASE 并做坡道补偿，避免非 D 档松手刹溜车。
    const bool gear_is_d =
        local_view.chassis_info->gear_info().has_gearbox_actual() &&
        local_view.chassis_info->gear_info().gearbox_actual() ==
            pnc::GearPosition::GEAR_D;
    if (gear_is_d) {
      cmd->mutable_vehicle_body_control()->set_epb_request(
          pnc::EpbRequest::RELEASE);
    }
    if (local_view.chassis_info->brake_info().has_epb_status() &&
        local_view.chassis_info->brake_info().epb_status() ==
            pnc::BrakeInfo::RELEASED) {
      slope_stop_epb_release_pending_ = false;
      slope_stop_enter_time_ = 0.0;
      slope_stop_epb_feedback_time_ = 0.0;
      slope_stop_epb_hold_active_ = false;
      AINFO << "EPB released, resume increasing wheel torque.";
    } else if (gear_is_d) {
      // 仅在 D 档且等待释放期间做坡道补偿，非 D 档时 EPB 保持施加无需补偿。
      double vehicle_pitch_angle =
      pnc::Clamp(pnc::TruckStateProvider::pitch(), -0.05, 0.05);
      vehicle_pitch_angle = pitch_angle_filter_.Filter(vehicle_pitch_angle);
      // down hill, pitch angle is positive; uphill, pitch angle is negative
      acceleration_cmd =  pnc::Clamp(-GRA_ACC * std::sin(vehicle_pitch_angle), 0.0, 0.5);
      recalculate_wheel_torque = true;
      ADEBUG << "EPB release pending, hold acceleration: "
             << acceleration_cmd;
    }
  }

  if (recalculate_wheel_torque) {
    wheel_torque_cmd =
        InverseLongitudinalModel(debug, local_view, acceleration_cmd);
  }

  debug->set_acc_after_slope_compensation(acceleration_cmd); // 用来排查保持坡停逻辑，但是减速度请求为0问题
  // 博世EBS临停保压模式请求
  if (is_bosch_ebs && is_in_lane_break_hold_mode_) {
    cmd->set_ebs_tmp_stop_req(true);
  } else {
    cmd->set_ebs_tmp_stop_req(false);
  }
  // control预建压请求，透传planning请求，识别急停请求预建压信号
  if (local_view.trajectory->brake_prefill_req() || is_emergency_brake) {
    cmd->set_brake_prefill_req(true);
  } else {
    cmd->set_brake_prefill_req(false);
  }
  previous_acceleration_cmd2_ = acceleration_cmd;

  ADEBUG << "wheel_torque_cmd after "
            "InverseLongitudinalModel: "
         << wheel_torque_cmd << ", real wheel torque: "
         << local_view.chassis_info->throttle_info().motor_torque_actual();

  // 7. acceleration and deceleration exchange strategy
  if (config_.enable_slope_compensation()) {
    double vehicle_pitch_angle = 0.0;
    vehicle_pitch_angle =
        pnc::Clamp(pnc::TruckStateProvider::pitch(), -0.05, 0.05);
    if (config_.enable_pitch_angle_filter()) {
      vehicle_pitch_angle = pitch_angle_filter_.Filter(vehicle_pitch_angle);
    }
    acceleration_cmd += (-0.5 * GRA_ACC * vehicle_pitch_angle);
    debug->set_acc_after_slope_compensation(acceleration_cmd);
    ADEBUG << "torque_cmd after slope compensation: " << acceleration_cmd;
  }
  // previous_acceleration_cmd_ = acceleration_cmd;

  double critical_acc_using_negative_torque = 0.0;
  if (veh_mass > 12000 && veh_mass < 19500) {
    critical_acc_using_negative_torque =
        FLAGS_ctrl_critical_acc_using_negative_torque_for_empty;
  } else if (veh_mass > 33000) {
    critical_acc_using_negative_torque =
        FLAGS_ctrl_critical_acc_using_negative_torque_for_full;
  } else {
    AWARN << "veh mass is neither empty nor full! use default critical acc";
    critical_acc_using_negative_torque =
        FLAGS_ctrl_critical_acc_using_negative_torque_for_full;
  }
  ADEBUG << "critical_acc_using_negative_torque: "
         << critical_acc_using_negative_torque;
  
  if(nv_ptr_ == nullptr) {
    AERROR << "nv_ptr_ is nullptr!";
  } else {
    (*nv_ptr_)["emergency_brake_state"] = is_emergency_brake;
  }

  // 8. negative torque and EBS brake exchange strategy
  double brake_acceleration_cmd = 0.0;
  bool emergency_negative_torque_hold = false;
  if (config_.enable_negative_torque_dec()) {
    if (is_bosch_ebs && !is_emergency_brake) {
      // 简化版：使用简单阈值切换EBS制动和扭矩驱动
      // acceleration_cmd < -0.1: 使用EBS制动，扭矩归零
      // acceleration_cmd > 0:    使用扭矩驱动，制动归零
      bool use_ebs_brake = false;
      if (acceleration_cmd < -0.1) {
        // EBS制动模式：输出制动减速度，扭矩归零
        use_ebs_brake = true;
        brake_acceleration_cmd = std::min(acceleration_cmd, 0.0);
        if (!is_in_lane_break_hold_mode_) {
          wheel_torque_cmd = 0.0;
        }
      } else {
        // 扭矩驱动模式：输出扭矩，制动归零
        use_ebs_brake = false;
        brake_acceleration_cmd = 0.0;
      }

      flag_use_negative_torque_ = false;
      flag_use_ebs_brake_ = use_ebs_brake;
    } else {
      // 负扭矩 + 计数器切换 + EBS延迟
      double veh_max_rng_tq = std::max(
          local_view.chassis_info->throttle_info().veh_max_rgn_tq(), -25000.0);
      ADEBUG << "config_.enable_negative_torque_dec(): "
            << config_.enable_negative_torque_dec()
            << ", veh_max_rng_tq: " << veh_max_rng_tq;

      ADEBUG << "wheel_torque_cmd: " << wheel_torque_cmd
            << " 0.98 * veh_max_rng_tq: " << 0.98 * veh_max_rng_tq;
      ADEBUG << "acceleration_cmd: " << acceleration_cmd;

      // 判断负扭矩是否可用
      double acc_change_value = -1.0;
      if (std::fabs(veh_max_rng_tq) <= 1e-3) {
        acc_change_value = 0.0;
        ADEBUG << "negative torque is unavailable";
      } else {
        acc_change_value = -1.0;
      }

      // 加减速切换逻辑
      const double kAccChangeBuffer = 0.2;
      if (acceleration_cmd <= acc_change_value - kAccChangeBuffer) {
        ++count_acc2dec_;
        count_dec2acc_ = 0;
      } else if (acceleration_cmd >= acc_change_value) {
        count_acc2dec_ = 0;
        ++count_dec2acc_;
      }
      ADEBUG << "FLAGS_ctrl_counter_threshold_before_using_ebs: "
            << FLAGS_ctrl_counter_threshold_before_using_ebs;
      const int theshold_switching_acc_dec =
          FLAGS_ctrl_counter_threshold_before_using_ebs;
      count_acc2dec_ =
          pnc::Clamp(count_acc2dec_, 0, 2 * theshold_switching_acc_dec);
      count_dec2acc_ =
          pnc::Clamp(count_dec2acc_, 0, 2 * theshold_switching_acc_dec);

      bool use_ebs_brake = false;
      if (count_dec2acc_ >= theshold_switching_acc_dec) {
        use_ebs_brake = false;
      } else if (count_acc2dec_ >= theshold_switching_acc_dec) {
        use_ebs_brake = true;
        ADEBUG << "count_acc2dec, use ebs brake";
      }

      if (preview_point_.a() <= -1.2) {
        use_ebs_brake = true;
      }

      // 急减工况：强制启用EBS制动，跳过计数器延迟
      if (is_urgent_deceleration) {
        use_ebs_brake = true;
        ADEBUG << "[UrgentDecel] force EBS brake";
      }

      // // 低速减速度缓冲区
      // if (pnc::TruckStateProvider::speed() <= 2.0) {
      //   if (acceleration_cmd < 0 && acceleration_cmd >= -0.4) {
      //     use_ebs_brake = false;
      //   }
      // }

      // // 跟停处理，需要ebs
      // const double kStationError = -2.0;
      // double station_error = injector_->station_error();
      // if (pnc::TruckStateProvider::speed() <= 2.0 &&
      //     (station_error < kStationError || path_remain_ < kStationError)) {
      //   use_ebs_brake = true;
      //   ADEBUG << "station error, use ebs brake";
      // }
      // ADEBUG << "station_error, path_remain_: " << station_error << ", "
      //        << path_remain_;

      // 是否使用负扭矩
      if (pnc::TruckStateProvider::speed() <= 3.0 / 3.6) {
        flag_use_negative_torque_ = false;
      } else if (pnc::TruckStateProvider::speed() >= 5.0 / 3.6) {
        flag_use_negative_torque_ = true;
      }
      ADEBUG << "flag_use_negative_torque: " << flag_use_negative_torque_;

      // 使用EBS制动
      double current_time = pnc::Time::NowInSeconds();
      double ebs_time_diff = current_time - ebs_active_time_;
      emergency_negative_torque_hold =
          is_emergency_brake && emergency_brake_active_ &&
          current_time - emergency_brake_start_time_ < 0.6;
      // 10km/h以下，EBI请求inactive，EBS不使用负扭矩，缩短负扭矩请求时间
      // 避免负扭矩和液压制动叠加导致车辆制动过度
      double kNormalNegativeTorqueHoldTime = 0.3;
      if (pnc::TruckStateProvider::speed() <= 10 / 3.6) { 
        kNormalNegativeTorqueHoldTime = 0.1;
      }
      
      ADEBUG << "use_ebs_brake: " << use_ebs_brake;
      ADEBUG << "ebs_time_diff: " << ebs_time_diff;
      ADEBUG << "emergency_negative_torque_hold: "
             << emergency_negative_torque_hold;
      if (use_ebs_brake) {
        ADEBUG << "dec as using ebs: " << brake_acceleration_cmd;
        brake_acceleration_cmd = std::min(acceleration_cmd, 0.0);

        if (!ebs_brake_was_active_) {
          ebs_brake_was_active_ = true;
          ebs_active_time_ = current_time;
        }
        if (!emergency_negative_torque_hold && ebs_time_diff >= kNormalNegativeTorqueHoldTime &&
            !is_in_lane_break_hold_mode_) {
          wheel_torque_cmd = 0.0;
        }
      } else {
        brake_acceleration_cmd = 0.0;
        ebs_brake_was_active_ = false;
      }

      // 低于10km/h，不能使用负扭矩（10以下负扭矩有问题）
      if (!flag_use_negative_torque_ && !emergency_negative_torque_hold) {
        brake_acceleration_cmd = std::min(acceleration_cmd, 0.0);
        // if (brake_acceleration_cmd < 0 && !is_in_lane_break_hold_mode_) {
        if (brake_acceleration_cmd < 0 && !is_in_lane_break_hold_mode_ && !FLAGS_ctrl_enable_dec_closed_loop) {
          brake_acceleration_cmd += -0.5;
        }
        wheel_torque_cmd = std::max(wheel_torque_cmd, 0.0);
        if (brake_acceleration_cmd == 0.0) {
          use_ebs_brake = false;
        } else {
          use_ebs_brake = true;
        }
      }
      // if (trajectory_message_->scenario_status().stage_type() ==
      //     pnc::StageType::EMERGENCY_PULL_OVER_APPROACH) {
      //   wheel_torque_cmd = std::min(wheel_torque_cmd, 0.0);
      //   ADEBUG << "stage type: EMERGENCY_PULL_OVER_APPROACH";
      // }

      flag_use_ebs_brake_ = use_ebs_brake;

      ADEBUG << "brake_acceleration_cmd: " << brake_acceleration_cmd
            << ", wheel_torque_cmd: " << wheel_torque_cmd;
    }
  } else {
    double dec_change_threshold =
        pnc::TruckStateProvider::speed() <= 62 / 3.6 ? -0.1 : -0.2;
    if (wheel_torque_cmd >= 500.0) {
      ++vehicle_acceleration_count_;
      vehicle_deceleration_count_ = 0;
    } else if (acceleration_cmd <= dec_change_threshold) {
      vehicle_acceleration_count_ = 0;
      ++vehicle_deceleration_count_;
    }

    const int control_command_switch_count = 5;
    vehicle_acceleration_count_ = pnc::Clamp(vehicle_acceleration_count_, 0,
                                             2 * control_command_switch_count);
    vehicle_deceleration_count_ = pnc::Clamp(vehicle_deceleration_count_, 0,
                                             2 * control_command_switch_count);

    int dec_change_count_threshold =
        pnc::TruckStateProvider::speed() <= 62 / 3.6 ? 1 : 5;
    if (vehicle_deceleration_count_ >= dec_change_count_threshold) {
      if (pnc::TruckStateProvider::speed() <= 62 / 3.6) {
        brake_acceleration_cmd = std::min(acceleration_cmd, -0.3);
      } else {
        brake_acceleration_cmd = std::min(acceleration_cmd, 0.0);
      }

      brake_acceleration_cmd = std::min(acceleration_cmd, 0.0);
      wheel_torque_cmd = 0;
    } else if (vehicle_acceleration_count_ >= control_command_switch_count) {
      brake_acceleration_cmd = 0.0;
    }
  }

  // add control decelerate rate limit
  if (!config_.enable_negative_torque_dec()) {
    brake_acceleration_cmd = pnc::Clamp(
        brake_acceleration_cmd,
        previous_brake_acceleration_cmd_ -
            config_.brake_acceleration_rate_limit() * 2 * FLAGS_control_period,
        previous_brake_acceleration_cmd_ +
            config_.brake_acceleration_rate_limit() * FLAGS_control_period);
  }

  // if vehicle not in gear D, set wheel torque to zero.
  ADEBUG << "real gear position: "
         << local_view.chassis_info->gear_info().gearbox_actual();
  if (local_view.chassis_info->gear_info().gearbox_actual() !=
      pnc::GearPosition::GEAR_D) {
    wheel_torque_cmd = 0.0;
  }

  // 12. wheel torque physics limit
  if (!config_.enable_negative_torque_dec()) {
    // 10. wheel torque rate limit
    wheel_torque_cmd = pnc::Clamp(
        wheel_torque_cmd,
        previous_wheel_torque_cmd_ -
            config_.wheel_torque_rate_limit() * 4 * FLAGS_control_period,
        previous_wheel_torque_cmd_ +
            config_.wheel_torque_rate_limit() * FLAGS_control_period);
    ADEBUG << "torque_cmd after rate limit: " << wheel_torque_cmd;

    // 11. wheel torque filter
    if (config_.enable_wheel_torque_filter()) {
      wheel_torque_cmd = wheel_torque_filter_.Filter(wheel_torque_cmd);
      ADEBUG << "torque_cmd after filter: " << wheel_torque_cmd;
    }

    wheel_torque_cmd =
        pnc::Clamp(wheel_torque_cmd, config_.wheel_torque_max_limit(),
                   config_.wheel_torque_min_limit());
    ADEBUG << "torque_cmd after physics limit: " << wheel_torque_cmd;
  } else if (is_emergency_brake) {
    ADEBUG << "emergency brake torque request bypasses rate limit: "
           << wheel_torque_cmd;
    wheel_torque_cmd =
        pnc::Clamp(wheel_torque_cmd, config_.wheel_torque_max_limit(),
                   config_.wheel_torque_min_limit());
  } else if (wheel_torque_cmd > 0.0) {
    wheel_torque_cmd = pnc::Clamp(
      wheel_torque_cmd,
      previous_wheel_torque_cmd_ -
          config_.wheel_torque_rate_limit() * 4 * FLAGS_control_period,
      previous_wheel_torque_cmd_ +
          config_.wheel_torque_rate_limit() * 4 * FLAGS_control_period);
    ADEBUG << "torque_cmd after rate limit else: " << wheel_torque_cmd;
    wheel_torque_cmd =
        std::min(wheel_torque_cmd, config_.wheel_torque_max_limit());
  } else {
    wheel_torque_cmd = pnc::Clamp(
      wheel_torque_cmd,
      previous_wheel_torque_cmd_ -
          config_.wheel_torque_rate_limit() * 4 * FLAGS_control_period,
      previous_wheel_torque_cmd_ +
          config_.wheel_torque_rate_limit() * 40 * FLAGS_control_period);   // wheel_torque_cmd <= 0.0 提高负扭矩退出速度
    ADEBUG << "torque_cmd after rate limit else: " << wheel_torque_cmd; 
    wheel_torque_cmd =
        std::max(wheel_torque_cmd, config_.wheel_torque_min_limit());
  }

  if (!flag_use_negative_torque_ && !emergency_negative_torque_hold) {
    wheel_torque_cmd = std::max(wheel_torque_cmd, 0.0);
  }

  if (last_stop_flag_ == 1 && trajectory_message_->replan_reason() != "lane_break") {
    start_control_counter_ = 60;
  }

  if (start_control_counter_ > 1) {
    start_control_counter_ = start_control_counter_ - 1;
  }
  ADEBUG << "start_control_counter_: " << start_control_counter_;

  if (trajectory_message_->replan_reason() == "lane_break") {
    last_stop_flag_ = 1;
  } else {
    last_stop_flag_ = 0;
  }
  ADEBUG << "last_stop_flag_: " << last_stop_flag_;


  // // 13. set control command for real vehicle
  // if (local_view.hnp_status->status() != pnc::HNPStatus::HNP_CONTROL &&
  //     local_view.hnp_status->status() != pnc::HNPStatus::HNP_MRM_1) {
  //   wheel_torque_cmd =
  //       local_view.chassis_info->throttle_info().motor_torque_actual();
  // }

  // 14. limit max_wheel_torque
  double veh_max_drv_tq =
      local_view.chassis_info->throttle_info().veh_max_drv_tq();
  double veh_max_rgn_tq =
      local_view.chassis_info->throttle_info().veh_max_rgn_tq();
  wheel_torque_cmd =
      pnc::Clamp(wheel_torque_cmd, veh_max_rgn_tq, veh_max_drv_tq);
  ADEBUG << "wheel_torque_cmd, veh_max_rgn_tq, veh_max_drv_tq: "
         << wheel_torque_cmd << ", " << veh_max_rgn_tq << ", "
         << veh_max_drv_tq;

  brake_acceleration_cmd = pnc::Clamp(
    brake_acceleration_cmd,
    previous_brake_acceleration_cmd_ -
        config_.brake_acceleration_rate_limit() * 3 * FLAGS_control_period,
    previous_brake_acceleration_cmd_ +
        config_.brake_acceleration_rate_limit() * FLAGS_control_period);

  // AEB test mode: set brake_acceleration_cmd to 0 and wheel_torque_cmd to non-negative
  if (FLAGS_ctrl_enable_aeb_test) {
    brake_acceleration_cmd = 0;
    wheel_torque_cmd = std::max(wheel_torque_cmd, 0.0);
    ADEBUG << "AEB test enabled, brake_acceleration_cmd: " << brake_acceleration_cmd
           << ", wheel_torque_cmd: " << wheel_torque_cmd;
  }

  cmd->set_decelerate(brake_acceleration_cmd);
  cmd->set_wheel_torque(wheel_torque_cmd);

  pre_acceleration_cmd_ = acceleration_cmd;
  previous_brake_acceleration_cmd_ = brake_acceleration_cmd;
  previous_wheel_torque_cmd_ = wheel_torque_cmd;

  ADEBUG << "wheel_torque_cmd: " << cmd->wheel_torque()
         << ", brake_acceleration_cmd: " << cmd->decelerate();

  cmd->set_speed(pnc::TruckStateProvider::speed());

  if (FLAGS_enable_simulation_mode) {
    double sim_acc = injector_->acceleration();
    sim_acc = pnc::Clamp(
        sim_acc,
        previous_sim_acc_ - config_.vehicle_jerk_limit() * FLAGS_control_period,
        previous_sim_acc_ +
            config_.vehicle_jerk_limit() * FLAGS_control_period);
    previous_sim_acc_ = sim_acc;
    cmd->set_acceleration(sim_acc);
    ADEBUG << "acceleration for simulation: " << cmd->acceleration();
  } else {
    cmd->set_acceleration(acceleration_cmd);
    ADEBUG << "acceleration for real vehicle test: " << cmd->acceleration();
  }

  // 14. set gear location
  CalculateGearPositionCommand(local_view, cmd);

  const double task_end_time = pnc::Time::NowInMilliSeconds();
  debug->set_cost_time(task_end_time - task_start_time);
  return true;
}

void WheelTorqueOptimizer::CalculateCommandByPathRemain(
    LongitudinalDebug *const debug, double *const acceleration_cmd) {
  // path remain calculation
  GetPathRemain(debug);

  if (full_stop_) {
    *acceleration_cmd =
        std::min(config_.standstill_acceleration(), *acceleration_cmd);
    ADEBUG << "stop position reached, acc: "
           << config_.standstill_acceleration();
    debug->set_is_full_stop(true);

    if (((std::fabs(preview_acceleration_reference_) >
              config_.max_abs_acceleration_when_stopped() ||
          std::fabs(preview_speed_reference_) >
              config_.max_abs_speed_when_stopped()) &&
         std::abs(path_remain_) > config_.max_path_length_when_stopped())) {
      ++quit_full_stop_count_;
    } else {
      quit_full_stop_count_ = 0;
    }
    if (quit_full_stop_count_ > config_.quit_full_stop_threshold()) {
      full_stop_ = false;
      quit_full_stop_count_ = 0;
    }
  } else {
    debug->set_is_full_stop(false);

    if (((std::fabs(preview_acceleration_reference_) <=
              config_.max_abs_acceleration_when_stopped() &&
          std::fabs(preview_speed_reference_) <=
              config_.max_abs_speed_when_stopped()) ||
         std::fabs(path_remain_) < config_.max_path_length_when_stopped())) {
      ++enter_full_stop_count_;
    } else {
      enter_full_stop_count_ = 0;
    }
    if (enter_full_stop_count_ > config_.enter_full_stop_threshold()) {
      full_stop_ = true;
      enter_full_stop_count_ = 0;
    }
  }
}

void WheelTorqueOptimizer::GetPathRemain(LongitudinalDebug *const debug) {
  const int stop_index = trajectory_message_->trajectory_point_size() - 1;

  if (std::fabs(trajectory_message_->trajectory_point(stop_index).v()) < 0.1) {
    ADEBUG << "the point as parking point.";
  } else {
    ADEBUG << "the point by speed condition.";
  }

  double s_matched = injector_->s_matched();
  debug->set_path_remain(
      trajectory_message_->trajectory_point(stop_index).path_point().s() -
      s_matched);
  path_remain_ =
      trajectory_message_->trajectory_point(stop_index).path_point().s() -
      s_matched;
  ADEBUG << "stop_index: " << stop_index << " stop_location_s: "
         << trajectory_message_->trajectory_point(stop_index).path_point().s()
         << " s_matched: " << s_matched;
}

double WheelTorqueOptimizer::InverseLongitudinalModel(
    LongitudinalDebug* const debug, const LocalView& local_view,
    const double& acceleration_cmd) {
  const double vehicle_mass = injector_->vehicle_mass();  // 11446 22360 kg
  debug->set_vehicle_mass(vehicle_mass);

  double force_rolling_resistance =
      vehicle_mass * GRA_ACC * config_.rolling_coefficient();

  double force_air_resistance = 0.5 * config_.aero_coefficient() *
                                config_.frontal_area() * config_.air_density() *
                                pnc::TruckStateProvider::speed() *
                                pnc::TruckStateProvider::speed();
  ADEBUG << "force_rolling_resistance: " << force_rolling_resistance
         << ", force_air_resistance: " << force_air_resistance
         << "vehicle_mass: " << vehicle_mass;

  // slope calculation
  double force_grade_resistance = 0.0;
  // if (config_.enable_slope_compensation()) {
  if (pnc::TruckStateProvider::speed() < 2.0) {
    double vehicle_pitch_angle =
        pnc::Clamp(pnc::TruckStateProvider::pitch(), -0.05, 0.05);
    if (config_.enable_pitch_angle_filter()) {
      vehicle_pitch_angle = pitch_angle_filter_.Filter(vehicle_pitch_angle);
    }

    debug->set_vehicle_pitch_angle(vehicle_pitch_angle);
    // down hill, pitch angle is positive; uphill, pitch angle is negative
    force_grade_resistance =
        -0.5 * vehicle_mass * GRA_ACC * std::sin(vehicle_pitch_angle);
    if (std::isnan(force_grade_resistance)) {
      force_grade_resistance = 0.0;
      AERROR << "vehicle_pitch_angle: " << vehicle_pitch_angle
             << "is not a number.";
    }

    debug->set_force_grade_resistance(force_grade_resistance);
    ADEBUG << "vehicle_pitch_angle: " << vehicle_pitch_angle
           << ", force_grade_resistance: " << force_grade_resistance;
  }

  double force_resistance = 0.0;
  if (config_.enable_resistance_force_table()) {
    force_resistance = resistance_force_interpolation_->Interpolate(
        std::make_pair(pnc::TruckStateProvider::speed() * 3.6, vehicle_mass));
  } else {
    force_resistance = force_rolling_resistance + force_air_resistance +
                       force_grade_resistance;
  }

  // kalman filter
  double force_resistance_kalman = force_resistance;
  double pitch =
      pnc::Clamp(pnc::TruckStateProvider::pitch(), -3.0 / 57.3, 0.0 / 57.3);
  double F_i =
      injector_->vehicle_mass() * GRA_ACC * pitch;
  double F_b = injector_->vehicle_mass() * previous_brake_acceleration_cmd_;
  double T_m = local_view.chassis_info->throttle_info().motor_torque_actual();
  double r = truck_param_.wheel_rolling_radius();
  if (pnc::TruckStateProvider::speed() <= 0.3) {
    T_m = std::max(T_m, 0.0);
  }
  bool is_stop = previous_brake_acceleration_cmd_ == -2 && pre_acceleration_cmd_ == -2;  // ????

  bool is_use_slop_and_brake = false;
  if (pnc::TruckStateProvider::speed() <= 3.0 / 3.6 && acceleration_cmd >= 0 &&
      trajectory_message_->scenario_status().scenario_type() !=
          pnc::ScenarioType::PLATOON_TOLL_GATE) {
    is_use_slop_and_brake = true;
  }
  ADEBUG << "is_use_slop_and_brake: " << is_use_slop_and_brake;

  if (!is_torque_observer_initialized_ || trajectory_message_->is_replan() || is_stop) {
    torque_kalman_filter_.Reset(pnc::TruckStateProvider::speed());
    is_torque_observer_initialized_ = true;
  } else {
    VectorXd in_velocity(1);
    VectorXd in_torque_divided_mass_radius(1);
    in_velocity << pnc::TruckStateProvider::speed();
    double one_divided_m_r = 1 / (injector_->vehicle_mass() * r);
    double in_torque = is_use_slop_and_brake ? T_m - F_i * r - F_b * r : T_m;
    in_torque_divided_mass_radius << in_torque * one_divided_m_r;
    double out_F_divided_m = torque_kalman_filter_.Update(
        in_velocity, in_torque_divided_mass_radius);
    force_resistance_kalman = out_F_divided_m * injector_->vehicle_mass();
    double force_resistance_kalman_limit = 1e6;
    force_resistance_kalman =
        pnc::Clamp(force_resistance_kalman, -force_resistance_kalman_limit,
                   force_resistance_kalman_limit);
    ADEBUG << "v, a_cmd: " << pnc::TruckStateProvider::speed() << ", "
           << acceleration_cmd;
  }

  // // limit
  // force_resistance_kalman = std::max(force_resistance_kalman, force_resistance);

  ADEBUG << "F_m, F_i, F_b: " << T_m / r << ", " << F_i << ", " << F_b;
  ADEBUG << "force_resistance_kalman, force_resistance: "
         << force_resistance_kalman << " N" << ", " << force_resistance << "N";

  // output
  double force_inertial = vehicle_mass * acceleration_cmd;
  // if (pnc::TruckStateProvider::speed() <= 3.0 / 3.6 &&
  //     is_use_slop_and_brake == false) {
  //   force_inertial = force_inertial * 2.0;
  // }
  ADEBUG << "force_inertial: " << force_inertial << "N";
  double wheel_torque = (force_resistance_kalman + force_inertial) * r;


  return wheel_torque;
}

void WheelTorqueOptimizer::CalculateGearPositionCommand(
    const LocalView& local_view, ControlCommand* const cmd) {
  // auto actual_gear = local_view.chassis_info->gear_info().gearbox_actual();
  // auto hnp_status = local_view.hnp_status->status();
  // ADEBUG << "hnp status: " << hnp_status << ", actual gear: " << actual_gear;

  // // 检测 hnp_status 变为 3 的上升沿，触发挂 D 挡并持续 200ms
  // static pnc::HNPStatus_Status prev_hnp_status = pnc::HNPStatus::HNP_OFF;
  // static double trigger_time = 0.0;
  // double now = pnc::Time::NowInSeconds();

  // if (hnp_status == pnc::HNPStatus::HNP_CONTROL &&
  //     prev_hnp_status != pnc::HNPStatus::HNP_CONTROL) {
  //   trigger_time = now;
  //   ADEBUG << "HNP activated (status -> 3), start 200ms gear D trigger";
  // }
  // prev_hnp_status = hnp_status;

  // double elapsed_ms = (now - trigger_time) * 1000.0;

  // if (trigger_time > 0.0 && elapsed_ms <= 200.0) {
  //   cmd->set_gear(pnc::GearPosition::GEAR_D);
  //   ADEBUG << "HNP gear D trigger active, elapsed: " << elapsed_ms << "ms";
  // } else {
  //   trigger_time = 0.0;
  //   cmd->set_gear(pnc::GearPosition::GEAR_UNKNOWN);
  // }
  
  const auto* trajectory = local_view.trajectory.get();
  const bool is_estop = trajectory != nullptr && trajectory->has_estop() &&
                        trajectory->estop().is_estop();
  const double speed = std::fabs(pnc::TruckStateProvider::speed());
  const auto gear_request =
      trajectory != nullptr ? trajectory->gear_request()
                            : pnc::GearPosition::GEAR_UNKNOWN;
  cmd->set_gear(pnc::GearPosition::GEAR_UNKNOWN);
  if (speed < 0.01) {   // 停稳才换挡；estop 下只允许 N，不允许 D
    if (gear_request == 1 && !is_estop) {
      cmd->set_gear(pnc::GearPosition::GEAR_D);
    } else if (gear_request == 3) {
      cmd->set_gear(pnc::GearPosition::GEAR_N);
    }
  }
}

void WheelTorqueOptimizer::Reset() {
  ADEBUG << "previous_acceleration_cmd_: " << previous_acceleration_cmd_;
  previous_acceleration_cmd_ = 0.0;
  previous_brake_acceleration_cmd_ = 0.0;
  previous_wheel_torque_cmd_ = 0.0;
  ebs_brake_was_active_ = false;
  ebs_active_time_ = 0.0;
  emergency_brake_active_ = false;
  emergency_brake_start_time_ = 0.0;
  epb_request_ = pnc::EpbRequest::INVALID;
  decel_error_integral_ = 0.0;
  filtered_acc_initialized_ = false;
  filtered_acc_ = 0.0;
  is_in_lane_break_hold_mode_ = false;
  speed_exit_hold_condition_ = false;
  slope_stop_enter_time_ = 0.0;
  slope_stop_exit_time_ = 0.0;
  slope_stop_epb_applied_ = false;
  slope_stop_epb_release_pending_ = false;
  slope_stop_epb_feedback_time_ = 0.0;
  slope_stop_epb_hold_active_ = false;
  planning_epb_apply_time_ = 0.0;
  accel_cmd_history_.clear();
  full_stop_ = false;
  InitKalmanFilter();
  acceleration_filter_.Reset();
  is_torque_observer_initialized_ = false;
  if (config_.enable_acceleration_mean_filter()) {
      acceleration_mean_filter_.Clear();
      ADEBUG << "clear acceleration_mean_filter_";
  }
}

}  // namespace control

}  // namespace deepway
