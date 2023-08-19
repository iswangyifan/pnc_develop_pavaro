/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/tasks/wheel_torque_optimizer.h"

#include <iomanip>

#include "common/math/math_utils.h"
#include "common/truck_state/truck_state_provider.h"
#include "control/common/control_gflags.h"
#include "math.h"

namespace deepway{
namespace control{

constexpr double GRA_ACC = 9.8;

WheelTorqueOptimizer::WheelTorqueOptimizer(
    const pnc::TaskConfig &config,
    const std::shared_ptr<DependencyInjector> &injector)
    : Task(config, injector) {}

WheelTorqueOptimizer::~WheelTorqueOptimizer() {}

bool WheelTorqueOptimizer::Init(const pnc::TaskConfig &config)
{
    config_ = config.wheel_torque_optimizer_config();
    // ADEBUG << "[WheelTorqueOptimizer] WheelTorqueOptimizerConfig: "
    //        << config_.ShortDebugString();

    truck_param_ = pnc::TruckConfigProvider::GetConfig();

    // init filers
    InitFilters();
    if (!LoadScheduler()) {
        return false;
    }

    // ADEBUG << "[WheelTorqueOptimizer] init success";
    return true;
}

bool WheelTorqueOptimizer::LoadScheduler()
{
    const auto &resistance_force_table = config_.resistance_force_table();
    pnc::Interpolation2D::DataType xyz1;
    for (const auto &scheduler : resistance_force_table.scheduler()) {
        xyz1.push_back(std::make_tuple(scheduler.speed_kph(), scheduler.mass_kg(), scheduler.force_n()));
    }
    resistance_force_interpolation_.reset(new pnc::Interpolation2D);
    if (!resistance_force_interpolation_->Init(xyz1)) {
        AERROR << "[WheelTorqueOptimizer] Fail to load resistance force table";
        return false;
    }
    return true;
}

void WheelTorqueOptimizer::InitFilters()
{
    // low pass filter
    if (config_.enable_wheel_torque_filter()) {
        wheel_torque_filter_ = pnc::SecondOrderLowPassFilter(
            FLAGS_control_period, config_.wheel_torque_filter_cutoff_freq());
    }

    if (config_.enable_acceleration_filter()) {
        acceleration_filter_ = pnc::SecondOrderLowPassFilter(
            FLAGS_control_period, config_.acceleration_filter_cutoff_freq());
    }
    AERROR << "[WheelTorqueOptimizer] FLAGS_control_period:" << FLAGS_control_period;
    AERROR << "[WheelTorqueOptimizer] acceleration_filter_cutoff_freq:" << config_.acceleration_filter_cutoff_freq();
    for(auto pr1:acceleration_filter_.denominators()){
        AERROR << "[WheelTorqueOptimizer] proc acceleration_filter_.denominators():" << pr1;
    }
    for(auto pr2:acceleration_filter_.numerators()){
        AERROR << "[WheelTorqueOptimizer] proc acceleration_filter_.numerators():" << pr2;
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

bool WheelTorqueOptimizer::Execute(const LocalView &local_view,
                                   ControlCommand *const cmd)
{
    const double task_start_time = pnc::Time::NowInMilliSeconds();

    trajectory_message_ = local_view.trajectory.get();
    trajectory_analyzer_ = TrajectoryAnalyzer(trajectory_message_);
    auto debug = cmd->mutable_debug()->mutable_longitudinal_debug();
    debug->Clear();

    // calculate preview point
    double current_control_time = pnc::Time::NowInSeconds();
    // ADEBUG << "[WheelTorqueOptimizer]  matched point time11: = " << std::fixed
    //        << std::setprecision(10) << current_control_time << " s. ";
    double preview_control_time =
        current_control_time + config_.preview_window() * FLAGS_control_period;

    pnc::TrajectoryPoint preview_point =
        trajectory_analyzer_.QueryNearestPointByAbsoluteTime(
            current_control_time);
    ADEBUG << "[WheelTorqueOptimizer] preview_point: "
           << preview_point.ShortDebugString();
    debug->mutable_preview_point()->CopyFrom(preview_point);
    // pre_current_control_time_ = current_control_time;

    preview_speed_reference_ = preview_point.v();
    preview_acceleration_reference_ = preview_point.a();
    // 1. get raw acceleration
    double acceleration_cmd = injector_->acceleration();
    // ADEBUG << "[WheelTorqueOptimizer] raw cmd after PathRemain: "
    //  << acceleration_cmd;

    // 2. judge enter full stop or not
    CalculateCommandByPathRemain(debug, &acceleration_cmd);
    // ADEBUG << "[WheelTorqueOptimizer] after PathRemain:"
    //        << acceleration_cmd;

    // 3. acceleration physics limit
    acceleration_cmd =
        pnc::Clamp(acceleration_cmd,
                   -1 * truck_param_.tractor_config().max_deceleration(),
                   truck_param_.tractor_config().max_acceleration());
    // ADEBUG << "[WheelTorqueOptimizer] cmd after physics limit: "
    //        << acceleration_cmd;

    // 4. vehicle stop logic
    acceleration_cmd_kinematic_ =
        -std::abs(injector_->s_dot_matched() * injector_->s_dot_matched() /
                  (2 * std::max(path_remain_, 0.1)));
    acceleration_cmd_kinematic_ =
        pnc::Clamp(acceleration_cmd_kinematic_, -2.0, 0.0);

    if (path_remain_ < 5.0 && pnc::TruckStateProvider::speed() <= 3.5) {
        acceleration_cmd =
            std::max(acceleration_cmd, acceleration_cmd_kinematic_);
        if (path_remain_ < 1.0 && preview_acceleration_reference_ < 0.01) {
            acceleration_cmd = std::min(acceleration_cmd, -1.0);
        }
        // if the vehicle pass stop point, take more brake
        if (path_remain_ < -1.0) {
            acceleration_cmd = std::min(acceleration_cmd, -2.0);
        }
    }
    if (path_remain_ <= 2.0 && pnc::TruckStateProvider::speed() <= 0.01 &&
        preview_acceleration_reference_ < 0.01) {
        acceleration_cmd = -1.0;
    }

    // 5. acceleration rate limit
    acceleration_cmd =
        pnc::Clamp(acceleration_cmd,
                   previous_acceleration_cmd_ - config_.vehicle_jerk_limit() * FLAGS_control_period,
                   previous_acceleration_cmd_ + config_.vehicle_jerk_limit() * FLAGS_control_period);
    previous_acceleration_cmd_ = acceleration_cmd;
    ADEBUG << "[WheelTorqueOptimizer] cmd after rate limit: "
           << acceleration_cmd;

    if (config_.enable_acceleration_filter()) {
        acceleration_cmd =
            acceleration_filter_.Filter(acceleration_cmd);
        ADEBUG << "[WheelTorqueOptimizer] cmd after filter: "
           << acceleration_cmd;
        // for(auto pr1:acceleration_filter_.denominators()){
        //     AERROR << "[WheelTorqueOptimizer] proc acceleration_filter_.denominators():" << pr1;
        // }
        // for(auto pr2:acceleration_filter_.numerators()){
        //     AERROR << "[WheelTorqueOptimizer] proc acceleration_filter_.numerators():" << pr2;
        // }
    }

    // 6. vice longitudinal dynamics
    double wheel_torque_cmd =
        InverseLongitudinalModel(debug, acceleration_cmd);
    // ADEBUG  << "[WheelTorqueOptimizer] wheel_torque_cmd after "
    // "InverseLongitudinalModel: " << wheel_torque_cmd;

    // 7. acceleration and deceleration exchange strategy
    // if (acceleration_cmd >= -0.2) {
    //     ++vehicle_acceleration_count_;
    //     vehicle_deceleration_count_ = 0;
    // } else {
    //     vehicle_acceleration_count_ = 0;
    //     ++vehicle_deceleration_count_;
    // }

    if (wheel_torque_cmd >= 500.0) {
        ++vehicle_acceleration_count_;
        vehicle_deceleration_count_ = 0;
    } else if(acceleration_cmd <= -0.2){
        vehicle_acceleration_count_ = 0;
        ++vehicle_deceleration_count_;
    }

    const int control_command_switch_count = 5;
    vehicle_acceleration_count_ = pnc::Clamp(vehicle_acceleration_count_, 0,
                                             2 * control_command_switch_count);
    vehicle_deceleration_count_ = pnc::Clamp(vehicle_deceleration_count_, 0,
                                             2 * control_command_switch_count);

    // // max motor torque is 500Nm
    // bool use_ebs_brake=1;
    double brake_acceleration_cmd = acceleration_cmd;
    // if (use_ebs_brake && vehicle_acceleration_count_ >= control_command_switch_count) {
    //     brake_acceleration_cmd = 0.0;
    // } else {
    //     wheel_torque_cmd = 0.0;
    //     brake_acceleration_cmd = pnc::Clamp(acceleration_cmd, -3.5, 0.0);
    // }
    if (vehicle_deceleration_count_ >= control_command_switch_count) {
        // cmd->set_decelerate(brake_acceleration_cmd);
        // cmd->set_wheel_torque(0);
        wheel_torque_cmd = 0;
    } else if(vehicle_acceleration_count_ >= control_command_switch_count){
        // cmd->set_decelerate(0.0);
        // cmd->set_wheel_torque(wheel_torque_cmd);
        brake_acceleration_cmd = 0.0;
    }

    if (pnc::TruckStateProvider::speed() <= 25 / 3.6 && wheel_torque_cmd <= 0) {
        wheel_torque_cmd = 0.0;
    }

    // 10. wheel torque rate limit，扭矩限制和车重有关
    wheel_torque_cmd = pnc::Clamp(
        wheel_torque_cmd,
        previous_wheel_torque_cmd_ - config_.wheel_torque_rate_limit()*FLAGS_control_period,
        previous_wheel_torque_cmd_ + config_.wheel_torque_rate_limit()*FLAGS_control_period);
    previous_wheel_torque_cmd_ = wheel_torque_cmd; // ??
    ADEBUG << "[WheelTorqueOptimizer] cmd after rate limit: " <<
    wheel_torque_cmd;

    // 11. wheel torque filter
    if (config_.enable_wheel_torque_filter()) {
        wheel_torque_cmd = wheel_torque_filter_.Filter(wheel_torque_cmd);
        ADEBUG << "[WheelTorqueOptimizer] cmd after filter: " <<
        wheel_torque_cmd;
    }

    // 12. wheel torque physics limit
    wheel_torque_cmd =
        pnc::Clamp(wheel_torque_cmd, config_.wheel_torque_max_limit(),
                   config_.wheel_torque_min_limit());
    ADEBUG << "[WheelTorqueOptimizer] cmd after physics limit: "
           << wheel_torque_cmd;

    // 13. set control command for real vehicle
    // use_ebs_brake = 1; // this meaning ?
    cmd->set_decelerate(brake_acceleration_cmd);
    cmd->set_wheel_torque(wheel_torque_cmd);

    ADEBUG << "[WheelTorqueOptimizer] wheel_torque_cmd: " <<
    cmd->wheel_torque(); 
    //ADEBUG << "[WheelTorqueOptimizer] brake_acceleration_cmd: "
    //        << cmd->decelerate();

    // accelerate_for_sim for simulation
    cmd->set_speed(pnc::TruckStateProvider::speed());
    // cmd->set_acceleration(brake_acceleration_cmd);
    double sim_acc = injector_->acceleration();
    sim_acc = pnc::Clamp(
        sim_acc,
        previous_sim_acc_ - config_.vehicle_jerk_limit() * FLAGS_control_period,
        previous_sim_acc_ + config_.vehicle_jerk_limit() * FLAGS_control_period);
    previous_sim_acc_ = sim_acc;

    cmd->set_acceleration(sim_acc);

    // ADEBUG << "[WheelTorqueOptimizer] acceleration for simulation: "
    //        << cmd->acceleration();

    // 14. set gear location, need add more algorithms in L4 project
    CalculateGearPositionCommand(local_view.chassis_info->gear_info().gearbox_actual(), cmd);

    const double task_end_time = pnc::Time::NowInMilliSeconds();
    debug->set_cost_time(task_end_time - task_start_time);
    return true;
}

void WheelTorqueOptimizer::CalculateCommandByPathRemain(
    LongitudinalDebug *const debug, double *const acceleration_cmd)
{
    // path remain calculation
    GetPathRemain(debug);

    if (full_stop_) {
        *acceleration_cmd = config_.standstill_acceleration();
        // ADEBUG << "[WheelTorqueOptimizer] stop position reached";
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
             std::abs(path_remain_) < config_.max_path_length_when_stopped())) {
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

void WheelTorqueOptimizer::GetPathRemain(LongitudinalDebug *const debug)
{
    int stop_index = 0;
    static constexpr double kSpeedThreshold = 1e-3;
    static constexpr double kForwardAccThreshold = -1e-2;
    static constexpr double kBackWardAccThreshold = 1e-1;
    static constexpr double kParkingSpeed = 0.1;
    if (trajectory_message_->direction() == pnc::Direction::FORWARD) {
        while (stop_index < trajectory_message_->trajectory_point_size()) {
            auto &current_trajectory_point =
                trajectory_message_->trajectory_point(stop_index);
            if (std::fabs(current_trajectory_point.v()) < kSpeedThreshold &&
                current_trajectory_point.a() > kForwardAccThreshold &&
                current_trajectory_point.a() < 0.0) {
                break;
            }
            stop_index++;
        }
    } else { // backward
        while (stop_index < trajectory_message_->trajectory_point_size()) {
            auto &current_trajectory_point =
                trajectory_message_->trajectory_point(stop_index);
            if (current_trajectory_point.v() < kSpeedThreshold &&
                current_trajectory_point.a() < kBackWardAccThreshold &&
                current_trajectory_point.a() > 0.0) {
                break;
            }
            stop_index++;
        }
    }

    if (stop_index == trajectory_message_->trajectory_point_size()) {
        stop_index--;
        if (std::fabs(trajectory_message_->trajectory_point(stop_index).v()) <
            kParkingSpeed) {
            // ADEBUG << "[WheelTorqueOptimizer] the point as parking point.";
        } else {
            // ADEBUG << "[WheelTorqueOptimizer] the point by speed condition.";
        }

        double s_matched = injector_->s_matched();
        debug->set_path_remain(
            trajectory_message_->trajectory_point(stop_index).path_point().s() -
            s_matched);
        path_remain_ =
            trajectory_message_->trajectory_point(stop_index).path_point().s() -
            s_matched;
        // ADEBUG << "[WheelTorqueOptimizer] path remain: " << path_remain_;
    }
}

double WheelTorqueOptimizer::InverseLongitudinalModel(
    LongitudinalDebug *const debug, const double &acceleration_cmd)
{
    bool use_resistance_force_calib = true;
    // vehicle mass need changed by time
    const double vehicle_mass = injector_->vehicle_mass(); // 11446 22360 kg
    // ADEBUG << "[WheelTorqueOptimizer] vehicle_mass: " << vehicle_mass;
    debug->set_vehicle_mass(vehicle_mass);
    double force_rolling_resistance =
        vehicle_mass * GRA_ACC * config_.rolling_coefficient();
    // ADEBUG << "[WheelTorqueOptimizer] force_rolling_resistance: "
    //        << force_rolling_resistance;

    double force_air_resistance = 0.5 * config_.aero_coefficient() *
                                  config_.frontal_area() * config_.air_density() *
                                  pnc::TruckStateProvider::speed() *
                                  pnc::TruckStateProvider::speed();
    // ADEBUG << "[WheelTorqueOptimizer] force_air_resistance: "
    //        << force_air_resistance;

    // slope calculation
    double vehicle_pitch_angle = 0.0;
    if (config_.enable_pitch_angle_filter()) {
        vehicle_pitch_angle =
            pitch_angle_filter_.Filter(pnc::TruckStateProvider::pitch());
    } else {
        vehicle_pitch_angle = pnc::TruckStateProvider::pitch();
    }

    double force_grade_resistance = 0.0;
    force_grade_resistance =
        vehicle_mass * GRA_ACC * std::sin(vehicle_pitch_angle);
    // ADEBUG << "[WheelTorqueOptimizer] force_grade_resistance: "
    //        << force_grade_resistance;

    double force_resistance = 0;
    if (use_resistance_force_calib) {
        force_resistance = resistance_force_interpolation_->Interpolate(
            std::make_pair(pnc::TruckStateProvider::speed() * 3.6, vehicle_mass));
    } else {
        force_resistance =
            force_rolling_resistance + force_air_resistance + force_grade_resistance;
    }

    double force_inertial = vehicle_mass * acceleration_cmd;
    // ADEBUG << "[WheelTorqueOptimizer] force_inertial: " << force_inertial;
    double wheel_torque =
        (force_resistance + force_inertial) * truck_param_.wheel_rolling_radius();
    return wheel_torque;
}

void WheelTorqueOptimizer::CalculateGearPositionCommand(
    const pnc::GearPosition &gear_position, ControlCommand *const cmd)
{
    if (std::fabs(pnc::TruckStateProvider::speed()) <
            config_.max_abs_speed_when_stopped() ||
        gear_position == pnc::GearPosition::NEUTRAL) {
        if (trajectory_message_->direction() == pnc::Direction::FORWARD) {
            cmd->set_gear(pnc::GearPosition::DRIVE);
        } else {
            cmd->set_gear(pnc::GearPosition::REVERSE);
        }
    } else {
        cmd->set_gear(gear_position);
    }
    // ADEBUG << "[WheelTorqueOptimizer] gear_position: " << cmd->gear();
}

void WheelTorqueOptimizer::Reset() {
    previous_acceleration_cmd_ = 0.0;
}

} // namespace control

} // namespace deepway
