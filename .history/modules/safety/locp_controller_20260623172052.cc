/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "locp_controller.h"

#include "common/file/file.h"
#include "common/logger.h"
#include "common/lookup_table_1d.h"
#include "common/safety_gflags.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/util/coordinate.h"

namespace {

const char* LocpStateName(deepway::safety::LocpState state) {
  switch (state) {
    case deepway::safety::LocpState::OFF:
      return "OFF";
    case deepway::safety::LocpState::MONITORING:
      return "MONITORING";
    case deepway::safety::LocpState::WARNING:
      return "WARNING";
    case deepway::safety::LocpState::ASSIST_READY:
      return "ASSIST_READY";
    case deepway::safety::LocpState::ACTIVE:
      return "ACTIVE";
    case deepway::safety::LocpState::HOLD:
      return "HOLD";
    case deepway::safety::LocpState::RECOVER:
      return "RECOVER";
    case deepway::safety::LocpState::FAILSAFE:
      return "FAILSAFE";
  }
  return "UNKNOWN";
}

const char* RiskLevelName(deepway::safety::RiskLevel risk) {
  switch (risk) {
    case deepway::safety::RiskLevel::NONE:
      return "NONE";
    case deepway::safety::RiskLevel::CAUTION:
      return "CAUTION";
    case deepway::safety::RiskLevel::ATTENTION:
      return "ATTENTION";
    case deepway::safety::RiskLevel::IMMINENT:
      return "IMMINENT";
    case deepway::safety::RiskLevel::CRITICAL:
      return "CRITICAL";
  }
  return "UNKNOWN";
}

}  // namespace

namespace deepway {
namespace safety {

bool LocpController::Init(const std::string& proto_config_file_path) {
  if (!pnc::File::GetProtoConfig<SafetyConfig>(proto_config_file_path,
                                               &config_)) {
    AERROR << "lat obstacle collision prevention init error. ";
    return false;
  }

  state_machine_.Init(config_);
  AINFO << "locp state machine init success. ";
  // log all loaded config parameters
  AINFO << "locp config: ego_max_acc_limit =" << config_.ego_max_acc_limit();
  AINFO << "ego_soft_brake_decel = " << config_.ego_soft_brake_decel();
  AINFO << "ego_max_brake_decel = " << config_.ego_max_brake_decel();
  AINFO << "lead_max_brake_decel = " << config_.lead_max_brake_decel();
  AINFO << "system_response_time = " << config_.system_response_time();
  AINFO << "vehicle_length = " << config_.vehicle_length();
  AINFO << "safe_distance_buffer = " << config_.safe_distance_buffer();
  AINFO << "warning_time_threshold = " << config_.warning_time_threshold();
  AINFO << "warning_ttc = " << config_.warning_ttc();
  AINFO << "occ_point_x_threshold = " << config_.occ_point_x_threshold();
  AINFO << "occ_point_y_threshold = " << config_.occ_point_y_threshold();
  AINFO << "occ_speed_threshold = " << config_.occ_speed_threshold();
  AINFO << "occ_warning_seq = " << config_.occ_warning_seq();
  AINFO << "occ_control_seq = " << config_.occ_control_seq();
  AINFO << "enable_check_obs_safety = " << config_.enable_check_obs_safety();
  AINFO << "enable_check_occ_safety = " << config_.enable_check_occ_safety();
  AINFO << "imminent_brake_cmd = " << config_.imminent_brake_cmd();
  AINFO << "decelerate_isvalid = " << config_.decelerate_isvalid();
  AINFO << "emergency_brake_required = " << config_.emergency_brake_required();
  AINFO << "enable_locp_function = " << config_.enable_locp_function();
  AINFO << "emergency_steering_required = "
        << config_.emergency_steering_required();
  AINFO << "steering = " << config_.steering();
  AINFO << "steering_isvalid = " << config_.steering_isvalid();
  AINFO << "steering_rate = " << config_.steering_rate();
  AINFO << "active_max_base_sec = " << config_.active_max_base_sec();
  AINFO << "locp_min_vehicle_speed = " << config_.locp_min_vehicle_speed();
  AINFO << "locp_max_vehicle_speed = " << config_.locp_max_vehicle_speed();
  AINFO << "hold_duration_sec = " << config_.hold_duration_sec();
  AINFO << "recover_max_sec = " << config_.recover_max_sec();
  AINFO << "max_offset_with_boundary = " << config_.max_offset_with_boundary();
  AINFO << "max_offset_no_boundary = " << config_.max_offset_no_boundary();
  AINFO << "duration_base = " << config_.duration_base();
  AINFO << "duration_speed_factor = " << config_.duration_speed_factor();
  AINFO << "lat_ttc_enter_assit_ready = "
        << config_.lat_ttc_enter_assit_ready();
  AINFO << "lat_distance_enter_assit_ready = "
        << config_.lat_distance_enter_assit_ready();
  AINFO << "lat_distance_exit_hold = " << config_.lat_distance_exit_hold();
  AINFO << "attention_lat_dis = " << config_.attention_lat_dis();
  AINFO << "immient_lat_dis = " << config_.immient_lat_dis();

  double max_offset_with_boundary = config_.max_offset_with_boundary();
  double max_offset_no_boundary = config_.max_offset_no_boundary();
  double duration_base = config_.duration_base();
  double duration_speed_factor = config_.duration_speed_factor();

  quintic_polynomial_planner_ =
      TrajectoryPlanner(max_offset_with_boundary, max_offset_no_boundary,
                        duration_base, duration_speed_factor);

  const auto& truck_config = pnc::TruckConfigProvider::GetConfig();
  wheel_base_tractor_ = truck_config.tractor_config().wheel_base();  // 5.9
  // const double back_overhang_length =
  // truck_config.tractor_config().back_overhang_length(); //1.454
  wehicle_width_ = truck_config.tractor_config().width();  // 2.55
  // const double wehicle_length = truck_config.tractor_config().length();
  // // 7.975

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
  ADEBUG << "locp_sequence number: " << safety->header().sequence_num();
  // const auto input_safety_level = safety->risk_level();
  auto locp_safety_level = pnc::SafetyOutput::NO_RISK;
  // safety related obstacle
  // if (!local_view_.safety_related_obstacles->has_header()) {
  //   AERROR << "Input obstacle is not ready!";
  //   safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_SAFETY_OBS_ERROR);
  // }

  // bool steer_valid =
  // local_view_.chassis_info->steer_info().steer_angle_isvalid();
  const double steer = local_view_.chassis_info->steer_info().steer_angle_actual();
  const double ego_yaw_rate = local_view_.localization->angular_velocity().z();
  const double ego_lateral_acceleration = local_view_.localization->linear_acceleration().y();
  const double ego_lateral_speed = local_view_.localization->linear_velocity().y();
  AINFO << "steer angle : " << steer * 57.3 << " degree";
  AINFO << "ego speed : " << pnc::TruckStateProvider::speed() * 3.6 << " kph";
  AINFO << "ego yaw rate : " << ego_yaw_rate;
  AINFO << "ego heading : " << pnc::TruckStateProvider::tractor_heading() * 57.3
        << " degree";
  AINFO << "ego lateral acceleration : " << ego_lateral_acceleration;
  AINFO << "ego lateral speed : " << ego_lateral_speed;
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

  left_occ_lon_distance_ = 25.0;
  left_occ_lat_distance_ = 10.0;

  right_occ_lon_distance_ = 25.0;
  right_occ_lat_distance_ = -10.0;

// NOTE the vehicle axle length is wheel_base_tractor_, width is wehicle_width_
//  draw ego rectangle box
//                     5.9 meter
//        ---------------------------------
//        |                               |
//        |                               |
//        ---------------------------------  2.55 meter
// TODO use collision cycle which has radius of 3 meter, anchor point (x,y):
// (0,0),(1.5,0),(3,0),(4.5,0),(6,0) to do collision detection, more accurate than
// rectangle box
//       0.0m    1.5m    3.0m    4.5m    6.0m
//  the numbering of these cycles:
//  1: (0.0, 0.0) 2: (1.5, 0.0) 3: (3.0, 0.0) 4: (4.5, 0.0) 5: (6.0, 0.0)

// #define kRadiusLarge_Debug 10.0  // for debug, use large radius to check if the logic of collision
        // detection works, will change to production value in final version
  constexpr double kCycle1CenterX = 0.0;
  constexpr double kCycle1CenterY = 0.0;
  constexpr double kCycle1Radius = 1.7;
  constexpr double kCycle2CenterX = 1.5;
  constexpr double kCycle2CenterY = 0.0;
  constexpr double kCycle2Radius = 1.8;
  constexpr double kCycle3CenterX = 3.0;
  constexpr double kCycle3CenterY = 0.0;
  constexpr double kCycle3Radius = 1.9;
  constexpr double kCycle4CenterX = 4.5;
  constexpr double kCycle4CenterY = 0.0;
  constexpr double kCycle4Radius = 2.0;
  constexpr double kCycle5CenterX = 6.0;
  constexpr double kCycle5CenterY = 0.0;
  constexpr double kCycle5Radius = 3.0;
  const double kLoopDelay = 1.0 / FLAGS_safety_loop_rate;     // 10 hz
  const double kEgoSpeed = pnc::TruckStateProvider::speed();  // m/s
  const double kEgoDistanceInLoop =
      kEgoSpeed *
      kLoopDelay;  // distance ego moves in one loop to compensate for the delay
                   // of one loop in collision detection

  const double kCycle1RadiusSquared = (kCycle1Radius + kEgoDistanceInLoop) *
                                     (kCycle1Radius + kEgoDistanceInLoop);
  const double kCycle2RadiusSquared = (kCycle2Radius + kEgoDistanceInLoop) *
                                     (kCycle2Radius + kEgoDistanceInLoop);
  const double kCycle3RadiusSquared = (kCycle3Radius + kEgoDistanceInLoop) *
                                     (kCycle3Radius + kEgoDistanceInLoop);
  const double kCycle4RadiusSquared = (kCycle4Radius + kEgoDistanceInLoop) *
                                     (kCycle4Radius + kEgoDistanceInLoop);
  const double kCycle5RadiusSquared = (kCycle5Radius + kEgoDistanceInLoop) *
                                     (kCycle5Radius + kEgoDistanceInLoop);
  // add ego distance in loop to cycle radius to
  // avoid missing collision due to ego movement in
  // one loop

  const auto is_colliding_with_cycle1 =
      [kCycle1CenterX, kCycle1CenterY, kCycle1RadiusSquared](
          double point_x, double point_y) -> bool {
    const double dx = point_x - kCycle1CenterX;
    const double dy = point_y - kCycle1CenterY;
    return dx * dx + dy * dy <= kCycle1RadiusSquared;
  };
  const auto is_colliding_with_cycle2 =
      [kCycle2CenterX, kCycle2CenterY, kCycle2RadiusSquared](
          double point_x, double point_y) -> bool {
    const double dx = point_x - kCycle2CenterX;
    const double dy = point_y - kCycle2CenterY;
    return dx * dx + dy * dy <= kCycle2RadiusSquared;
  };
  const auto is_colliding_with_cycle3 =
      [kCycle3CenterX, kCycle3CenterY, kCycle3RadiusSquared](
          double point_x, double point_y) -> bool {
    const double dx = point_x - kCycle3CenterX;
    const double dy = point_y - kCycle3CenterY;
    return dx * dx + dy * dy <= kCycle3RadiusSquared;
  };  
  const auto is_colliding_with_cycle4 =
      [kCycle4CenterX, kCycle4CenterY, kCycle4RadiusSquared](
          double point_x, double point_y) -> bool {
    const double dx = point_x - kCycle4CenterX;
    const double dy = point_y - kCycle4CenterY;
    return dx * dx + dy * dy <= kCycle4RadiusSquared;
  };
  const auto is_colliding_with_cycle5 =
      [kCycle5CenterX, kCycle5CenterY, kCycle5RadiusSquared](
          double point_x, double point_y) -> bool {
    const double dx = point_x - kCycle5CenterX;
    const double dy = point_y - kCycle5CenterY;
    return dx * dx + dy * dy <= kCycle5RadiusSquared;
  };
  const auto is_colliding_with_front = [is_colliding_with_cycle4,
                                      is_colliding_with_cycle5](
                                     double point_x, double point_y) -> bool {
    return is_colliding_with_cycle4(point_x, point_y) ||
           is_colliding_with_cycle5(point_x, point_y);
  };
  const double kLateralBoundary = 4.0;
  // for debug, use large lateral boundary to check if
  // the logic of collision detection works, will
  // change to 4.0 in final version
  // auto occ_polygons = local_view_.occ_detection->polygons();
  auto occ_polygons = local_view_.occ_detection->occ_obstacles();
  if (occ_polygons.empty()) {
    AINFO << "No OCC detection in road.";
  } else {
    // choose nearest lateral points from colliding OCC points
    for (const auto& occ_polygon : occ_polygons) {
      for (const auto& occ_point : occ_polygon.points()) {
        const double point_x = occ_point.x();
        const double point_y = occ_point.y();

        if (point_x > 10.0 || point_x < 0.0 ||
            std::fabs(point_y) > kLateralBoundary) {
          continue;
        }

        if (!is_colliding_with_front(point_x, point_y)) {
          continue;
        }

        if (point_y > wehicle_width_ / 2.0) {
          // left
          if (point_y < left_occ_lat_distance_) {
            left_occ_lat_distance_ = point_y;
            left_occ_lon_distance_ = point_x;
          }

        } else if (point_y < -1 * wehicle_width_ / 2.0) {
          // right
          if (point_y > right_occ_lat_distance_) {
            right_occ_lat_distance_ = point_y;
            right_occ_lon_distance_ = point_x;
          }
        }

        ADEBUG << "cycle4 collision point x: " << point_x << " y: " << point_y;

        // double occ_lat_dis_threshold =
        //     vehicle_heading * occ_point.x() +
        //     front_delta / 2.0 / wheel_base_tractor * occ_point.x() *
        //     occ_point.x();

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

  ADEBUG << "occ summary: left(lat=" << left_occ_lat_distance_
         << ", lon=" << left_occ_lon_distance_
         << ") right(lat=" << right_occ_lat_distance_
         << ", lon=" << right_occ_lon_distance_ << ")";

  // limit to low vehciel speed
  double ego_speed = pnc::TruckStateProvider::speed();
  ADEBUG << "ego_speed_mps: " << ego_speed;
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
  input_.right_lat_ttc = 5.0;
  input_.right_lat_dist = right_occ_lat_distance_;

  const auto evaluate_lat_risk = [this](double lateral_clearance) {
    if (lateral_clearance < config_.immient_lat_dis()) {
      ADEBUG << "lateral_clearance=" << lateral_clearance
             << " < imminent_lat_dis=" << config_.immient_lat_dis();
      return safety::RiskLevel::IMMINENT;
    }
    if (lateral_clearance < config_.attention_lat_dis()) {
      ADEBUG << "lateral_clearance=" << lateral_clearance
             << " < attention_lat_dis=" << config_.attention_lat_dis();
      return safety::RiskLevel::ATTENTION;
    }
    return safety::RiskLevel::NONE;
  };

  const double left_lateral_clearance =
      left_occ_lat_distance_ - wehicle_width_ / 2.0;
  const double right_lateral_clearance =
      -right_occ_lat_distance_ - wehicle_width_ / 2.0;

  // Use the closer side to drive scalar lat_dist consumed by state machine.
  const bool dominant_left_side =
      left_lateral_clearance <= right_lateral_clearance;
  input_.lat_dist =
      dominant_left_side
          ? left_occ_lat_distance_
          : right_occ_lat_distance_;  // NOTE: this is the distance from ego to
                                      // obstacle

  const auto left_risk = evaluate_lat_risk(left_lateral_clearance);
  const auto right_risk = evaluate_lat_risk(right_lateral_clearance);

  // Special case: bilateral imminent squeeze should avoid steering
  // intervention.
  if (left_risk == safety::RiskLevel::IMMINENT &&
      right_risk == safety::RiskLevel::IMMINENT) {
    input_.risk = safety::RiskLevel::ATTENTION;
    AWARN << "bilateral imminent lateral risk detected; downgrading controller "
             "input to ATTENTION";
  } else {
    // Default merge: pick highest unilateral severity.
    input_.risk = (left_risk > right_risk) ? left_risk : right_risk;
  }

  AINFO << "locp lateral summary: ego_speed_kph=" << input_.v_kph
        << " left_clearance=" << left_lateral_clearance
        << " right_clearance=" << right_lateral_clearance
        << " dominant_side=" << (dominant_left_side ? "left" : "right")
        << " lat_dist_to_obstacle=" << input_.lat_dist
        << " left_risk=" << RiskLevelName(left_risk)
        << " right_risk=" << RiskLevelName(right_risk)
        << " input_risk=" << RiskLevelName(input_.risk);

  // update state machine
  state_machine_.Update(input_, output_);
  // Sanity check: intervention direction must match obstacle side when ACTIVE,
  // and must stay neutral outside ACTIVE.
  const bool obstacle_on_right = (input_.lat_dist < 0.0);
  const double expected_intervention_direction = obstacle_on_right ? 1.0 : -1.0;

  if (output_.state == LocpState::ACTIVE) {
    if (std::fabs(output_.intervention_direction -
                  expected_intervention_direction) > 1e-6) {
      AWARN << "intervention_direction mismatch: state=ACTIVE"
            << " lat_dist=" << input_.lat_dist
            << " expected_direction=" << expected_intervention_direction
            << " actual_direction=" << output_.intervention_direction;
    } else {
      ADEBUG << "intervention_direction check passed: state=ACTIVE"
             << " obstacle_side=" << (obstacle_on_right ? "right" : "left")
             << " direction=" << output_.intervention_direction;
    }
  } else if (std::fabs(output_.intervention_direction) > 1e-6) {
    AWARN << "unexpected nonzero intervention_direction outside ACTIVE"
          << " state=" << static_cast<int>(output_.state)
          << " lat_dist=" << input_.lat_dist
          << " direction=" << output_.intervention_direction;
  }

  // end of sanity check
  static auto last_state_ = output_.state;
  if (output_.state != last_state_) {
    AINFO << "locp state transition: " << LocpStateName(last_state_) << " -> "
          << LocpStateName(output_.state);
    last_state_ = output_.state;
  }
  // output_.allow_steering = FLAGS_allow_steering; // disable hard code

  AINFO << "locp output state: " << LocpStateName(output_.state)
        << " allow_steering=" << output_.allow_steering
        << " allow_braking=" << output_.allow_braking
        << " intervention_direction=" << output_.intervention_direction;

  // set flag for debug
  // output_.intervention_direction = FLAGS_intervention_direction_for_test; //
  // 1 FOR left; //NOTE disable hardcode

  const bool turn_light =
      local_view_.chassis_info->vehicle_body_info().left_turn_signal();

  ADEBUG << "turn_light=" << turn_light;

  // NOTE add desired_d calibration curve
  const auto desired_d_calibration_points =
      std::vector<std::pair<double, double>>{
          {20.0, 0.3},
          {30.0, 0.4},
          {50.0, 0.8},
      };

  const auto desired_d_calibration_LUT = LookupTable1D(
      desired_d_calibration_points, LookupTable1D::ExtrapolationMode::kClamp);

  // if (input_.risk == safety::RiskLevel::IMMINENT || output_.allow_steering ||
  if (output_.allow_steering ||                       //NOTE if risk level is imminent, but locp could be off. this will falsely trigger steering intervention, so only use allow_steering flag to trigger intervention, which is decided by state machine logic
      (turn_light && FLAGS_locp_test)) {
    // 3. state trajectory planner
    double y0 = 0.0;
    double vy0 = 0.0;
    double ay0 = 0.0;
    double desired_d = desired_d_calibration_LUT.Lookup(input_.v_kph);

    if (output_.intervention_direction < 0) {
      desired_d = -desired_d;
    }
    AINFO << "locp trajectory request: desired_direction="
          << (output_.intervention_direction > 0 ? "left" : "right")
          << " desired_d=" << desired_d;
    const auto& v_kph = input_.v_kph;
    bool boundary_valid = false;
    double max_left_allowed = 0.5;
    double max_right_allowed = 0.5;

    // active state execute once

    if (!trajectory_generated_) {
      if (!quintic_polynomial_planner_.GenerateTrajectory(
              y0, vy0, ay0, desired_d, v_kph, boundary_valid, max_left_allowed,
              max_right_allowed)) {
        AERROR << "quintic_polynomial_planner failed ! ";
        return false;
      } else {
        AINFO << "locp trajectory generated: duration="
              << quintic_polynomial_planner_.GetDuration() << " target_offset="
              << quintic_polynomial_planner_.GetTargetOffset();
        ADEBUG << "planned trajectory follows below";
        quintic_polynomial_planner_.TrajectoryDebug();
        trajectory_generated_ = true;
        exe_start_time_ = pnc::Time::NowInMilliSeconds();

        // record local position

        auto localize_pose = pnc::TruckStateProvider::localize_pose();
        origin_localization_x_ = localize_pose.x;
        origin_localization_y_ = localize_pose.y;
        origin_localization_heading_ = localize_pose.heading;
      }
    } else {
      ADEBUG << "trajectory already generated";
    }

    // 4. lateral pid controller
    const double now = pnc::Time::NowInMilliSeconds();
    double delta_timer = (now - exe_start_time_) / 1000.0;

    double steer_cmd = 0.0;
    if (delta_timer > quintic_polynomial_planner_.GetDuration()) {
      // if (false) {
      AINFO << "locp trajectory phase complete: transitioning to HOLD";
    } else {
      double y_ref = 0.0;
      double ay_ref = 0.0;
      double vy_ref = 0.0;
      quintic_polynomial_planner_.GetReference(delta_timer, y_ref, vy_ref,
                                               ay_ref);

      auto localize_pose = pnc::TruckStateProvider::localize_pose();
      double x_local = localize_pose.x;
      double y_local = localize_pose.y;
      pnc::TransformLocalToVehicleCoord(
          origin_localization_x_, origin_localization_y_,
          origin_localization_heading_, &x_local, &y_local);
      double heading_local = pnc::NormalizeAngle(localize_pose.heading -
                                                 origin_localization_heading_);
      ADEBUG << "trajectory tracking state: y_local=" << y_local
             << " heading_local=" << heading_local;

      steer_cmd = cascade_pid_.Compute(y_ref, ay_ref, y_local, heading_local,
                                       ego_speed);  // rad

      timer_ += (1.0 / static_cast<double>(FLAGS_safety_loop_rate));
      ADEBUG << "trajectory ref: timer=" << timer_ << " y_ref=" << y_ref
             << " ay_ref=" << ay_ref;
    }

    double steer_cmd_deg = steer_cmd * 1424.5;
    steer_cmd_deg = pnc::Clamp(
        steer_cmd_deg, -config_.steering_rate() * 0.5,
        config_.steering_rate() *
            0.5);  // limit steer angle to avoid too aggressive intervention,
                   // will tune the factor in final version
    // double steer_cmd_deg = steer_cmd *
    // truck_param_.tractor_config().steer_ratio() * 180 / M_PI;

    safety->set_risk_type(pnc::SafetyOutput::LAT_NOT_VEHICLE_RISK);
    safety->set_risk_level(pnc::SafetyOutput::IMMINENT_BRAKE);
    locp_safety_level = pnc::SafetyOutput::IMMINENT_BRAKE;

    if (!FLAGS_locp_test) {
      safety->set_emergency_steering_required(
          config_.emergency_steering_required());
      safety->set_steering(config_.steering());
      safety->set_steering_rate(config_.steering_rate());
      safety->set_steering_isvalid(config_.steering_isvalid());
    } else {
      safety->set_emergency_steering_required(true);
      safety->set_steering(steer_cmd_deg);
      safety->set_steering_rate(200.0);
      safety->set_steering_isvalid(true);
    }

    AINFO << "locp steering command: steer_cmd_deg=" << steer_cmd_deg;

    // 5. dec command
    if (output_.allow_braking) {
      locp_safety_level = pnc::SafetyOutput::CRITICAL;  
      safety->set_risk_level(pnc::SafetyOutput::CRITICAL);
      safety->set_emergency_brake_required(config_.emergency_brake_required());
      // safety->set_decelerate(config_.imminent_brake_cmd());
      // safety->set_decelerate_isvalid(config_.decelerate_isvalid());
      AINFO << "locp combined command: steering plus braking enabled";
    }

  } else if (input_.risk == safety::RiskLevel::ATTENTION) {
    AWARN << "locp lateral warning: steering inhibited, holding warning output";
    safety->set_risk_type(pnc::SafetyOutput::LAT_NOT_VEHICLE_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
    locp_safety_level = pnc::SafetyOutput::WARNING;
    timer_ = 0.0;
    trajectory_generated_ = false;
  } else {
    ADEBUG << "locp no lateral risk";
    locp_safety_level = pnc::SafetyOutput::NO_RISK;
    timer_ = 0.0;
    trajectory_generated_ = false;
  }


  AINFO << "locp risk_level: " << locp_safety_level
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
