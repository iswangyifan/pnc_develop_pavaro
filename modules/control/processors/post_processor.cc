/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "processors/post_processor.h"

#include <iomanip>

#include "common/math/math_utils.h"
#include "common/time/time.h"
#include "math.h"

#include "common/gflags/global_gflags.h"
#include "common/planning_estop_type.h"

namespace deepway {
namespace control {

bool PostProcessor::Init(const PostProcessorConfig &control_conf) {
  control_conf_ = control_conf;
  // ADEBUG << "[PostProcessor] PostProcessorConfig: "
  //        << control_conf.ShortDebugString();
  return true;
}

bool PostProcessor::Init(const PostProcessorConfig &control_conf,
                         const std::shared_ptr<DependencyInjector> &injector) {
  injector_ = injector;
  truck_param_ = pnc::TruckConfigProvider::GetConfig();
  return Init(control_conf);
}

bool PostProcessor::Proc(const LocalView &local_view,
                         ControlCommand *control_command) {
  const double task_start_time = pnc::Time::NowInMilliSeconds();

  auto debug = control_command->mutable_debug()->mutable_post_debug();

  if (first_frame_) {
    first_frame_ = false;
  }
  const PlanningEstopType planning_estop_type =
      injector_->planning_estop_type();
  const bool keep_lateral_control_with_brake_estop =
      planning_estop_type ==
      PlanningEstopType::kKeepLateralControlWithBrake;
  const bool keep_calculated_lateral =
      keep_lateral_control_with_brake_estop && !injector_->estop();
  const bool estop_control =
      injector_->estop() || keep_lateral_control_with_brake_estop;
  if (estop_control) {
    ADEBUG << "estop_control, hnp_status: " << local_view.hnp_status->status();
    if (local_view.hnp_status->status() == pnc::HNPStatus::HNP_CONTROL ||
        local_view.hnp_status->status() == pnc::HNPStatus::HNP_MRM_1 ||
        local_view.hnp_status->status() == pnc::HNPStatus::HNP_MRM_2 ||
        local_view.hnp_status->status() == pnc::HNPStatus::HNP_MRM_3) {
      if (std::fabs(pnc::TruckStateProvider::speed()) < 0.5) {
        AINFO << "postprocessor estop control command !";
      } else {
        AERROR << "postprocessor estop control command !";
      }

    } else {
      ADEBUG << "postprocessor estop control command !";
    }
    debug->set_is_estop(true);
    // set emergency stop command
    control_command->set_wheel_torque(0.0);
    if (!keep_calculated_lateral) {
      if (!first_frame_) {
        control_command->set_steering(pre_steering_target_);
      } else {
        control_command->set_steering(
            pnc::TruckStateProvider::steering_angle() *
            truck_param_.tractor_config().steer_ratio() * 180 / M_PI);  //
      }
    }

    if (keep_lateral_control_with_brake_estop) {
      control_command->set_acceleration(FLAGS_emergency_stop_brake);
      control_command->set_decelerate(FLAGS_emergency_stop_brake);
    } else {
      control_command->set_acceleration(control_conf_.soft_estop_brake());
      control_command->set_decelerate(control_conf_.soft_estop_brake());
    }
    
    control_command->set_steering_rate(495.0);

    ADEBUG << "ESTOP, speed: "
           << local_view.chassis_info->vehicle_speed_info().speed();
    if (local_view.chassis_info->vehicle_speed_info().speed() < 0.3 &&
        local_view.trajectory->estop().is_estop()) {
      control_command->set_gear(pnc::GearPosition::GEAR_N);
      ADEBUG << "ESTOP, full stop, set gear to N";
    } 
    // else {
    //   control_command->set_gear(pnc::GearPosition::GEAR_D);
    // }
  }
  const auto hnp_status = local_view.hnp_status->status();
  if (hnp_status == pnc::HNPStatus::HNP_OFF ||
      hnp_status == pnc::HNPStatus::HNP_REJECT ||
      hnp_status == pnc::HNPStatus::HNP_READY ||
      hnp_status == pnc::HNPStatus::HNP_FAILURE) {
    control_command->set_steering(
        pnc::TruckStateProvider::steering_angle() * 180.0 / M_PI);
  }

  pre_steering_target_ = control_command->steering();
  const double curent_time = pnc::Time::NowInSeconds();

  control_command->mutable_header()->set_timestamp_sec(curent_time);
  control_command->mutable_header()->set_module_name("control");
  control_command->mutable_header()->set_sequence_num(++control_count_);

  if (local_view.hnp_status->status() == pnc::HNPStatus::HNP_CONTROL ||
      local_view.hnp_status->status() == pnc::HNPStatus::HNP_MRM_1 ||
      local_view.hnp_status->status() == pnc::HNPStatus::HNP_MRM_2 ||
      local_view.hnp_status->status() == pnc::HNPStatus::HNP_MRM_3) {
    control_command->set_decelerate_isvalid(true);
    control_command->set_wheel_torque_isvalid(true);
    control_command->set_steering_isvalid(true);
    if (local_view.chassis_info->vehicle_body_info().black_trst_vld() || FLAGS_ctrl_enable_bosch_simple_ebs_switch || local_view.chassis_info->vehicle_body_info().kemi_or_bosch_ebs_config()) {  // USE BOSCH EBS SWITCH
      const double enter_threshold = -3.000000;
      const double exit_threshold = -1.000000;
      
      if (is_emergency_brake_active_) {
        if (control_command->decelerate() > exit_threshold) {
          is_emergency_brake_active_ = false;
          emergency_brake_suppressed_by_stop_ = false;
          control_command->set_emergency_brake_flag(false);
          ADEBUG << "emergency brake flag: false (exit hysteresis)";
        } else if (local_view.chassis_info->vehicle_speed_info().speed() < 0.05) {
          control_command->set_emergency_brake_flag(false);
          emergency_brake_suppressed_by_stop_ = true;
          ADEBUG << "emergency brake flag: false (vehicle stopped, keep deceleration)";
        } else {
          control_command->set_emergency_brake_flag(true);
        }
      } else {
        if (control_command->decelerate() < enter_threshold &&
            control_command->decelerate() > -8.000000 &&
            (!emergency_brake_suppressed_by_stop_ ||
             local_view.chassis_info->vehicle_speed_info().speed() > 0.8)) {
          is_emergency_brake_active_ = true;
          emergency_brake_suppressed_by_stop_ = false;
          control_command->set_emergency_brake_flag(true);
          ADEBUG << "emergency brake flag: true (enter hysteresis)";
        } else {
          control_command->set_emergency_brake_flag(false);
        }
      }
    } else {
      if (control_command->decelerate() < -4.000000 &&
        control_command->decelerate() > -8.000000) {
        control_command->set_emergency_brake_flag(true);
        ADEBUG << "emergency brake flag: "
              << control_command->emergency_brake_flag();
      } else {
        control_command->set_emergency_brake_flag(false);
      }
    }
  } else {
    control_command->set_decelerate_isvalid(false);
    control_command->set_wheel_torque_isvalid(false);
    control_command->set_steering_isvalid(false);
    control_command->set_emergency_brake_flag(false);
    is_emergency_brake_active_ = false;
  }

  // directly transmission signal from planning module
  control_command->mutable_vehicle_body_control()->set_turn_signal(
      local_view.trajectory->vehicle_body_control().turn_signal());
  control_command->mutable_vehicle_body_control()->set_low_beam(
      local_view.trajectory->vehicle_body_control().low_beam());
  control_command->mutable_vehicle_body_control()->set_high_beam(
      local_view.trajectory->vehicle_body_control().high_beam());
  control_command->mutable_vehicle_body_control()->set_overtake_light(
      local_view.trajectory->vehicle_body_control().overtake_light());
  control_command->mutable_vehicle_body_control()->set_front_fog_light(
      local_view.trajectory->vehicle_body_control().front_fog_light());

  control_command->mutable_vehicle_body_control()->set_wiper(
      local_view.trajectory->vehicle_body_control().wiper());
  control_command->mutable_vehicle_body_control()->set_horn(
      local_view.trajectory->vehicle_body_control().horn());

  control_command->mutable_vehicle_body_control()->set_emergency_light(
      local_view.trajectory->vehicle_body_control().emergency_light());
  // control_command->mutable_vehicle_body_control()->set_temporary_stop_request(
  //     local_view.trajectory->vehicle_body_control().temporary_stop_request());
  // control_command->mutable_vehicle_body_control()->set_epb_request(
  //     local_view.trajectory->vehicle_body_control().epb_request());

  // visualization_debug
  ADEBUG << "==================Control Visualization==================";
  if (local_view.hnp_status->status() == pnc::HNPStatus::HNP_CONTROL ||
      local_view.hnp_status->status() == pnc::HNPStatus::HNP_MRM_1 ||
      local_view.hnp_status->status() == pnc::HNPStatus::HNP_MRM_2 ||
      local_view.hnp_status->status() == pnc::HNPStatus::HNP_MRM_3) {
    const double visualization_debug_time = pnc::Time::NowInMilliSeconds();
    ControlVisualization(control_command);
    ADEBUG << "visualization_debug_time:"
           << pnc::Time::NowInMilliSeconds() - visualization_debug_time
           << " ms.";
  }

  const double task_end_time = pnc::Time::NowInMilliSeconds();
  debug->set_cost_time(task_end_time - task_start_time);

  return true;
}

void PostProcessor::ControlVisualization(
    ControlCommand *const control_command) {
  auto resample_trajectory =
      control_command->debug().mpc_sl_debug().resample_trajectory();
  auto predicted_trajectory =
      control_command->debug().mpc_sl_debug().predicted_trajectory();
  if (predicted_trajectory.size() < 1) {
    return;
  }

  control_command->mutable_visualization_debug()->Clear();
  // x and y position
  ADEBUG << "xy plot";
  pnc::Chart *chart_x_y =
      control_command->mutable_visualization_debug()->add_charts();
  chart_x_y->set_title("x_y_resample_vs_predicted");
  chart_x_y->mutable_options()->mutable_x()->set_min(-10.0);
  chart_x_y->mutable_options()->mutable_x()->set_max(50.0);
  chart_x_y->mutable_options()->mutable_x()->set_label_string("x(m)");
  chart_x_y->mutable_options()->mutable_y()->set_min(-1.0);
  chart_x_y->mutable_options()->mutable_y()->set_max(1.0);
  chart_x_y->mutable_options()->mutable_y()->set_label_string("y(m)");

  pnc::Line *line_resample = chart_x_y->add_line();
  line_resample->set_label("resample");
  (*line_resample->mutable_properties())["color"] = "k";
  for (const auto &pt : resample_trajectory) {
    pnc::Point2D *point2d = line_resample->add_point();
    if (FLAGS_use_utm_coordinate) {
      double dx = pt.path_point().x() - pnc::TruckStateProvider::tractor_x();
      double dy = pt.path_point().y() - pnc::TruckStateProvider::tractor_y();
      double theta = - pnc::TruckStateProvider::tractor_heading();
      double rotated_dx = dx * std::cos(theta) - dy * std::sin(theta);
      double rotated_dy = dx * std::sin(theta) + dy * std::cos(theta);
      point2d->set_x(rotated_dx);
      point2d->set_y(rotated_dy);
    } else {
      point2d->set_x(pt.path_point().x());
      point2d->set_y(pt.path_point().y());
    }
  }
  pnc::Line *line_predicted = chart_x_y->add_line();
  line_predicted->set_label("predicted");
  (*line_predicted->mutable_properties())["color"] = "r";
  for (const auto &pt : predicted_trajectory) {
    pnc::Point2D *point2d = line_predicted->add_point();
    if (FLAGS_use_utm_coordinate) {
      double dx = pt.path_point().x() - pnc::TruckStateProvider::tractor_x();
      double dy = pt.path_point().y() - pnc::TruckStateProvider::tractor_y();
      double theta = - pnc::TruckStateProvider::tractor_heading();
      double rotated_dx = dx * std::cos(theta) - dy * std::sin(theta);
      double rotated_dy = dx * std::sin(theta) + dy * std::cos(theta);
      point2d->set_x(rotated_dx);
      point2d->set_y(rotated_dy);
    } else {
      point2d->set_x(pt.path_point().x());
      point2d->set_y(pt.path_point().y());
    }
  }

  // theta
  ADEBUG << "theta plot";
  pnc::Chart *chart_theta =
      control_command->mutable_visualization_debug()->add_charts();
  chart_theta->set_title("theta_resample_vs_predicted");
  chart_theta->mutable_options()->mutable_x()->set_min(-0.3);
  chart_theta->mutable_options()->mutable_x()->set_max(3.1);
  chart_theta->mutable_options()->mutable_x()->set_label_string("t(s)");
  chart_theta->mutable_options()->mutable_y()->set_label_string("heading(deg)");
  chart_theta->mutable_options()->mutable_y()->set_min(-180.0);
  chart_theta->mutable_options()->mutable_y()->set_max(180.0);

  pnc::Line *line_resample_theta = chart_theta->add_line();
  line_resample_theta->set_label("resample");
  (*line_resample_theta->mutable_properties())["color"] = "k";
  pnc::Line *line_predicted_theta = chart_theta->add_line();
  line_predicted_theta->set_label("predicted");
  (*line_predicted_theta->mutable_properties())["color"] = "r";

  for (int i = 0; i < predicted_trajectory.size(); i++) {
    if (i == 0) {
      chart_theta->mutable_options()->mutable_y()->set_min(
          resample_trajectory[i].path_point().theta() * 180 / M_PI - 3);
      chart_theta->mutable_options()->mutable_y()->set_max(
          predicted_trajectory[i].path_point().theta() * 180 / M_PI + 3);
    }
    pnc::Point2D *point2d = line_resample_theta->add_point();
    point2d->set_x(predicted_trajectory[i].relative_time());
    point2d->set_y(resample_trajectory[i].path_point().theta() * 180 / M_PI);

    pnc::Point2D *point = line_predicted_theta->add_point();
    point->set_x(predicted_trajectory[i].relative_time());
    point->set_y(predicted_trajectory[i].path_point().theta() * 180 / M_PI);
  }

  // steer
  double wheel_base = truck_param_.tractor_config().wheel_base();
  wheel_base *= (1 + 0.001 *
      pnc::TruckStateProvider::speed() * pnc::TruckStateProvider::speed());

  pnc::Chart *chart_steer =
      control_command->mutable_visualization_debug()->add_charts();
  chart_steer->set_title("steer_resample_vs_predicted");
  chart_steer->mutable_options()->mutable_x()->set_min(0);
  chart_steer->mutable_options()->mutable_x()->set_max(3.1);
  chart_steer->mutable_options()->mutable_x()->set_label_string("t(s)");
  chart_steer->mutable_options()->mutable_y()->set_label_string("steer(deg)");
  chart_steer->mutable_options()->mutable_y()->set_min(-800.0);
  chart_steer->mutable_options()->mutable_y()->set_max(800.0);

  pnc::Line *line_resample_steer = chart_steer->add_line();
  line_resample_steer->set_label("resample");
  (*line_resample_steer->mutable_properties())["color"] = "k";
  pnc::Line *line_predicted_steer = chart_steer->add_line();
  line_predicted_steer->set_label("predicted");
  (*line_predicted_steer->mutable_properties())["color"] = "r";

  for (int i = 0; i < predicted_trajectory.size(); i++) {
    if (i == 0) {
      chart_steer->mutable_options()->mutable_y()->set_min(
          std::atan(wheel_base * resample_trajectory[i].path_point().kappa()) * 
        180 / M_PI * truck_param_.tractor_config().steer_ratio() - 3);
      chart_steer->mutable_options()->mutable_y()->set_max(
          std::atan(wheel_base * resample_trajectory[i].path_point().kappa()) * 
        180 / M_PI * truck_param_.tractor_config().steer_ratio() + 3);
    }
    pnc::Point2D *point2d = line_resample_steer->add_point();
    point2d->set_x(predicted_trajectory[i].relative_time());
    point2d->set_y(std::atan(wheel_base * resample_trajectory[i].path_point().kappa()) * 
        180 / M_PI * truck_param_.tractor_config().steer_ratio());

    pnc::Point2D *point = line_predicted_steer->add_point();
    point->set_x(predicted_trajectory[i].relative_time());
    point->set_y(std::atan(wheel_base * predicted_trajectory[i].path_point().kappa()) * 
        180 / M_PI * truck_param_.tractor_config().steer_ratio());
  }

  // // speed
  // pnc::Chart *chart_speed =
  //     control_command->mutable_visualization_debug()->add_charts();
  // chart_speed->set_title("speed_resample_vs_predicted");
  // chart_speed->mutable_options()->mutable_x()->set_min(-0.3);
  // chart_speed->mutable_options()->mutable_x()->set_max(2.1);
  // chart_speed->mutable_options()->mutable_x()->set_label_string("t(s)");
  // chart_speed->mutable_options()->mutable_y()->set_label_string("speed(m/s)");
  // const double max_speed =
  //     resample_trajectory[0].v() >
  //             resample_trajectory[resample_trajectory.size() - 1].v()
  //         ? resample_trajectory[0].v()
  //         : resample_trajectory[resample_trajectory.size() - 1].v();
  // const double min_speed =
  //     resample_trajectory[0].v() <
  //             resample_trajectory[resample_trajectory.size() - 1].v()
  //         ? resample_trajectory[0].v()
  //         : resample_trajectory[resample_trajectory.size() - 1].v();
  // chart_speed->mutable_options()->mutable_y()->set_min(min_speed - 2.0);
  // chart_speed->mutable_options()->mutable_y()->set_max(max_speed + 2.0);

  // pnc::Line *line_resample_speed = chart_speed->add_line();
  // line_resample_speed->set_label("resample");
  // (*line_resample_speed->mutable_properties())["color"] = "k";

  // pnc::Line *line_predicted_speed = chart_speed->add_line();
  // line_predicted_speed->set_label("predicted");
  // (*line_predicted_speed->mutable_properties())["color"] = "r";

  // for (int i = 0; i < predicted_trajectory.size(); i++) {
  //   pnc::Point2D *point2d = line_resample_speed->add_point();
  //   point2d->set_x(predicted_trajectory[i].relative_time());
  //   point2d->set_y(resample_trajectory[i].v());

  //   pnc::Point2D *point = line_predicted_speed->add_point();
  //   point->set_x(predicted_trajectory[i].relative_time());
  //   point->set_y(predicted_trajectory[i].v());
  // }

  // // acceleration
  // pnc::Chart *chart_acceleration =
  //     control_command->mutable_visualization_debug()->add_charts();
  // chart_acceleration->set_title("acceleration_resample_vs_predicted");
  // chart_acceleration->mutable_options()->mutable_x()->set_min(-0.3);
  // chart_acceleration->mutable_options()->mutable_x()->set_max(2.1);
  // chart_acceleration->mutable_options()->mutable_x()->set_label_string("t(s)");
  // chart_acceleration->mutable_options()->mutable_y()->set_label_string(
  //     "acceleration(m/s2)");
  // const double max_acc =
  //     resample_trajectory[1].a() >
  //             resample_trajectory[resample_trajectory.size() - 1].a()
  //         ? resample_trajectory[1].a()
  //         : resample_trajectory[resample_trajectory.size() - 1].a();
  // const double min_acc =
  //     resample_trajectory[1].a() <
  //             resample_trajectory[resample_trajectory.size() - 1].a()
  //         ? resample_trajectory[1].a()
  //         : resample_trajectory[resample_trajectory.size() - 1].a();
  // chart_acceleration->mutable_options()->mutable_y()->set_min(min_acc - 0.5);
  // chart_acceleration->mutable_options()->mutable_y()->set_max(max_acc + 0.5);

  // pnc::Line *line_resample_acc = chart_acceleration->add_line();
  // line_resample_acc->set_label("resample");
  // (*line_resample_acc->mutable_properties())["color"] = "k";

  // pnc::Line *line_predicted_acc = chart_acceleration->add_line();
  // line_predicted_acc->set_label("predicted");
  // (*line_predicted_acc->mutable_properties())["color"] = "r";

  // for (int i = 1; i < predicted_trajectory.size(); i++) {
  //   pnc::Point2D *point2d = line_resample_acc->add_point();
  //   point2d->set_x(predicted_trajectory[i].relative_time());
  //   point2d->set_y(resample_trajectory[i].a());

  //   pnc::Point2D *point = line_predicted_acc->add_point();
  //   point->set_x(predicted_trajectory[i].relative_time());
  //   point->set_y(predicted_trajectory[i].a());
  // }
}

}  // namespace control
}  // namespace deepway
