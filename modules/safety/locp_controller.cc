/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "locp_controller.h"

#include "common/file/file.h"
#include "common/logger/logger.h"
#include "common/safety_gflags.h"
#include "common/truck_state/truck_state_provider.h"

#include "common/time/time.h"


namespace deepway {
namespace safety {

bool LocpController::Init(const std::string& proto_config_file_path) {
  if (!pnc::File::GetProtoConfig<SafetyConfig>(proto_config_file_path,
                                               &config_)) {
    AERROR << "lat obstacle collision prevention init error. ";
    return false;
  }

  state_machine_.Init(config_);

  double max_offset_with_boundary = config_.max_offset_with_boundary();
  double max_offset_no_boundary = config_.max_offset_no_boundary();
  double duration_base = config_.duration_base();
  double duration_speed_factor = config_.duration_speed_factor();

  quintic_polynomial_planner_ =
      TrajectoryPlanner(max_offset_with_boundary, max_offset_no_boundary,
                        duration_base, duration_speed_factor);


  const auto& truck_config = pnc::TruckConfigProvider::GetConfig();
  wheel_base_tractor_ = truck_config.tractor_config().wheel_base(); // 5.9
  // const double back_overhang_length = truck_config.tractor_config().back_overhang_length(); //1.454
  wehicle_width_ = truck_config.tractor_config().width(); // 2.55
  // const double wehicle_length = truck_config.tractor_config().length(); // 7.975

  double dt = 1.0 / FLAGS_safety_loop_rate;
  cascade_pid_ = CascadePid(wheel_base_tractor_, dt);
  AINFO << "locp init success. ";
  return true;
}

bool LocpController::Process(const LocalView& local_view,
                             pnc::SafetyOutput* const safety) {
  if (!config_.enable_locp_function()) {
    AINFO << "skip LocpController by config.";
    return true;
  }

  // 0. input messge
  local_view_ = local_view;
  ADEBUG << "sequence number: " << safety->header().sequence_num();

  // safety related obstacle
  // if (!local_view_.safety_related_obstacles->has_header()) {
  //   AERROR << "Input obstacle is not ready!";
  //   safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_SAFETY_OBS_ERROR);
  // }

  // bool steer_valid =
      // local_view_.chassis_info->steer_info().steer_angle_isvalid();
  double steer = local_view_.chassis_info->steer_info().steer_angle_actual();
  AINFO << "steer angle : " << steer;
  // double front_delta = steer / 1423.9 * (steer_valid ? 1 : 0);

  // const double vehicle_heading = pnc::TruckStateProvider::tractor_heading();




  // occ polygen
  if (!local_view_.occ_detection->has_header()) {
    AERROR << "occ polygen is not ready!";
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR);
    if (!FLAGS_locp_test) {
      return true;
    }
    
  }

  // 1. lat risk level, set input value
  auto occ_polygons = local_view_.occ_detection->polygons();
  if (occ_polygons.empty()) {
    AINFO << "no occ detection in road.";
  } else {
    // choose nearest lat points , too stupid
    for (const auto& occ_polygon : occ_polygons) {
      for (const auto& occ_point : occ_polygon.points()) {
      
      
      
        if (occ_point.x() > 10.0 || occ_point.x() < 0.0 ||
            std::fabs(occ_point.y()) > 4.0 ) {
          continue;
        }
        

        if (occ_point.y() > wehicle_width_ / 2.0) {
          // left
          if (occ_point.y() < right_occ_lat_distance_)
          {
            left_occ_lat_distance_ = occ_point.y();
            left_occ_lon_distance_ = occ_point.x();
          }
          


          
        } else if (occ_point.y() < -1 * wehicle_width_ / 2.0 ) {
          // right
          if (occ_point.y() > left_occ_lat_distance_)
          {
            right_occ_lat_distance_ = occ_point.y();
            right_occ_lon_distance_ = occ_point.x();
          }          

        }
        
        // double occ_lat_dis_threshold =
        //     vehicle_heading * occ_point.x() +
        //     front_delta / 2.0 / wheel_base_tractor * occ_point.x() * occ_point.x();

        // if (std::fabs(occ_point.y() - occ_lat_dis_threshold) > 1.8) {
        //   AINFO << "lat distance too far .";
        //   continue;
        // }

        // if (occ_point.x() < occ_lon_distance_) {
        //   occ_lon_distance_ = occ_point.x();
        //   occ_lat_distance_ = occ_point.y();
        // }
      }

    }
  }

  AINFO << "right_occ_lat_distance_: "  << right_occ_lat_distance_;
  AINFO << "right_occ_lon_distance_: "  << right_occ_lon_distance_;

  AINFO << "left_occ_lat_distance_: "  << left_occ_lat_distance_;
  AINFO << "left_occ_lon_distance_: "  << left_occ_lon_distance_;


  // limit to low vehciel speed
  double ego_speed = pnc::TruckStateProvider::speed();
  // if ((ego_speed * 3.6) > 20.0) {
  //   AINFO << "vehicle speed too high. ";
  //   return true;
  // }

  // set state machine input value by risk condition
  input_.risk = safety::RiskLevel::NONE;
  input_.v_kph = ego_speed * 3.6;
  input_.turn_signal = false;
  input_.brake_pedal = false;
  input_.lane_boundary_valid = true;
  input_.system_health = true;
  input_.lat_ttc = 5.0;
  input_.lat_dist = left_occ_lat_distance_;
  input_.right_lat_ttc = 5.0;
  input_.right_lat_dist = right_occ_lat_distance_;


  //right

  if (left_occ_lat_distance_ - wehicle_width_/ 2.0 < config_.immient_lat_dis() ) {
    input_.risk = safety::RiskLevel::IMMINENT;

  }  else if (left_occ_lat_distance_ - wehicle_width_/ 2.0 < config_.attention_lat_dis() ) {
    input_.risk = safety::RiskLevel::ATTENTION;
  } else {
    input_.risk = safety::RiskLevel::NONE;
  }
  
  


  //left

    if ( -1 * right_occ_lat_distance_ - wehicle_width_/ 2.0  < config_.immient_lat_dis()) {
    input_.risk = safety::RiskLevel::IMMINENT;
  } else if (-1 * right_occ_lat_distance_ -  wehicle_width_/ 2.0>  config_.attention_lat_dis())
  {
    input_.risk = safety::RiskLevel::ATTENTION;

  } else {
    input_.risk = safety::RiskLevel::NONE;
  }
  
  
  AINFO << "input risk: " << input_.risk;



  AINFO << "2. locp state machine. ";
  state_machine_.Update(input_, output_);

  if (output_.state != last_state_) {
    AINFO << "State changed to " << static_cast<int>(output_.state);
    last_state_ = output_.state;
  }

  // set flag for debug
  output_.intervention_direction = FLAGS_intervention_direction_for_test; // 1 FOR left;
  output_.allow_steering = FLAGS_allow_steering;

  AINFO << "process according to state machine. ";
  if (output_.state < LocpState::WARNING && !FLAGS_locp_test) {
    AINFO << "no lateral risk ";
    safety->set_risk_type(pnc::SafetyOutput::NO_RISK_TYPE);
    safety->set_risk_level(pnc::SafetyOutput::NO_RISK);
    timer_ = 0.0;
    trajectory_generated_ = false;
  } else if ((output_.state == LocpState::WARNING ||
             output_.state == LocpState::ASSIST_READY) && !FLAGS_locp_test) {
    AWARN << "lateral warning state. ";
    safety->set_risk_type(pnc::SafetyOutput::LAT_NOT_VEHICLE_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
    timer_ = 0.0;
    trajectory_generated_ = false;
  // } else if (output_.state == LocpState::ACTIVE ||
  //            output_.state == LocpState::HOLD ||
  //            output_.state == LocpState::RECOVER) {

    } else if (output_.allow_steering) {
    // 3. state trajectory planner
    double y0 = 0.0;
    double vy0 = 0.0;
    double ay0 = 0.0;
    double desired_d = 0.5;

    if (output_.intervention_direction > 0) {
      desired_d = -0.5;
    }
    AINFO  << "desired_d: " << desired_d;
    double v_kph = ego_speed * 3.6;
    bool boundary_valid = false;
    double max_left_allowed = 0.0;
    double max_right_allowed = 0.0;

    // active state execute once

    if (!trajectory_generated_)
    {
        if (!quintic_polynomial_planner_.GenerateTrajectory(
                y0, vy0, ay0, desired_d, v_kph, boundary_valid, max_left_allowed,
                max_right_allowed)) {
          AERROR << "quintic_polynomial_planner failed ! ";
          return false;
        } else {
          AINFO << "trajectory duration: "
                << quintic_polynomial_planner_.GetDuration()
                << " , trajectory target offset: "
                << quintic_polynomial_planner_.GetTargetOffset();
          AINFO << "planned trajectory: " ;
          quintic_polynomial_planner_.TrajectoryDebug();
          trajectory_generated_ = true;
          exe_start_time_ = pnc::Time::NowInMilliSeconds();

          // record local position

            auto localize_pose = pnc::TruckStateProvider::localize_pose();
            origin_localization_x_  = localize_pose.x;
            origin_localization_y_ = localize_pose.y;
            origin_localization_heading_ = localize_pose.heading;

        }
    } else {
      AINFO << "trajectory already generated. ";
    }
    
    


    // 4. lateral pid controller
    AINFO << "trajectory_generated : " << trajectory_generated_;
    
    
    const double now = pnc::Time::NowInMilliSeconds();
    double delta_timer = (now - exe_start_time_) / 1000.0;
    AINFO << "delta_timer: "  << delta_timer;
    
    double steer_cmd = 0.0;
    if (delta_timer > quintic_polynomial_planner_.GetDuration()) {
      AINFO <<"transition to HOLD state";
    } else {
      double y_ref = 0.0;
      double ay_ref = 0.0;
      double vy_ref = 0.0;
      quintic_polynomial_planner_.GetReference(delta_timer, y_ref, vy_ref, ay_ref);

      auto localize_pose = pnc::TruckStateProvider::localize_pose();
      double localization_x_  = localize_pose.x;
      double localization_y_ = localize_pose.y;
      double localization_heading_ = localize_pose.heading;


      double dx = localization_x_ - origin_localization_x_;
      double dy = localization_y_ - origin_localization_y_;
      double cos_yaw = std::cos(origin_localization_heading_);
      double sin_yaw = std::sin(origin_localization_heading_);

      // double x_local =  dx * cos_yaw + dy * sin_yaw;
      double y_local = -dx * sin_yaw + dy * cos_yaw;
      double heading_local = localization_heading_ - origin_localization_heading_;
      AINFO << "y_local: " << y_local << " , heading_local : " << heading_local;


      steer_cmd  = cascade_pid_.Compute(y_ref, ay_ref, y_local, heading_local, ego_speed);  //rad
      
      timer_ += (1 / FLAGS_safety_loop_rate);
      AINFO << "timer: " << timer_ << " , y_ref : " << y_ref << " , ay_ref : " << ay_ref;
    }
    
    

    safety->set_risk_type(pnc::SafetyOutput::LAT_NOT_VEHICLE_RISK);
    safety->set_risk_level(pnc::SafetyOutput::IMMINENT_BRAKE);
    safety->set_emergency_steering_required(
        config_.emergency_steering_required());
    safety->set_steering(config_.steering());
    safety->set_steering_rate(config_.steering_rate());
    safety->set_steering_isvalid(config_.steering_isvalid());


    // safety->set_emergency_steering_required(true);
    // safety->set_steering(steer_cmd);
    // safety->set_steering_rate(200.0);
    // safety->set_steering_isvalid(true);

    AINFO <<"steering command: " << steer_cmd;


    // 5. dec command
    if (output_.allow_braking)
    {
      safety->set_risk_level(pnc::SafetyOutput::CRITICAL);
      safety->set_emergency_brake_required(config_.emergency_brake_required());
      safety->set_decelerate(config_.imminent_brake_cmd());
      safety->set_decelerate_isvalid(config_.decelerate_isvalid());
      AINFO <<"steering and brake command. ";
    }
    

  } else {
    AINFO << "other locp state. ";
    timer_ = 0.0;
    trajectory_generated_ = false;
  }
  

  AINFO << "locp risk_level: " << safety->risk_level()
        << " ,emergency_steering_required: "
        << safety->emergency_steering_required();
  return true;
}

pnc::SafetyOutput::RiskLevel LocpController::ComputeRisk() {
  return pnc::SafetyOutput::NO_RISK;
}

void LocpController::GenerateTrajectory() {}

void LocpController::Reset() {}

}  // namespace safety
}  // namespace deepway
