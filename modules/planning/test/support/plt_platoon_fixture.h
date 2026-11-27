#ifndef PLANNING_TEST_SUPPORT_PLT_PLATOON_FIXTURE_H_
#define PLANNING_TEST_SUPPORT_PLT_PLATOON_FIXTURE_H_

#include <cmath>
#include <list>
#include <memory>
#include <string>
#include <vector>

#include "common/obstacle/obstacle.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/planning_internal/planning_internal.h"
#include "gtest/gtest.h"
#include "lead_vehicle.pb.h"
#include "localization.pb.h"
#include "perception_obstacle.pb.h"
#include "platoon/follow_vehicle.h"
#include "platoon/lead_vehicle.h"
#include "platoon/platoon_instruction.h"
#include "platoon/target_vehicle.h"
#include "platoon_state.pb.h"
#include "pnc_map/pure_pursuite_controller.h"
#include "pnc_map/reference_line.h"
#include "pnc_map_config.pb.h"
#include "support/a_truck_state_helper.h"
#include "support/planning_test_env.h"

namespace deepway {
namespace planning {
namespace test {

// Shared builders for platoon singletons. Each TEST resets singleton state
// because a direct gtest binary shares one process.
class PlatoonFixture : public ::testing::Test {
 protected:
  // Flags InitFlags reloads from planning.conf. Reapply after every Apply.
  struct RuntimeFlags {
    bool use_leader_history_data = true;
    bool use_quintic_curve_for_leader_vehicle = false;
    bool use_target_vehicle_history_data = false;
    bool use_lane_center_line_follow_social_vehicle = false;
    bool enable_direct_use_v2v_acceleration = true;
    bool use_utm_coordinate = false;
  };

  // One lead-vehicle sample in the vehicle frame (use_utm_coordinate is false).
  struct LeaderSample {
    double t = 0.0;
    double ego_x = 100.0;
    double ego_y = 50.0;
    double ego_heading = 0.0;
    double ego_speed = 10.0;
    double lead_x = 30.0;
    double lead_y = 0.0;
    double lead_theta = 0.0;
    double lead_speed = 10.0;
    double lead_acc = 0.0;
    int id = 99990;
    bool has_vehicle_pos = true;
    int vehicle_pos = 1;
    bool with_header = true;
    bool with_header_timestamp = true;
    bool has_localization_pose = false;
    double localization_pose_x = 0.0;
    double localization_pose_y = 0.0;
    double localization_pose_theta = 0.0;
    bool with_leader = true;
    bool left_signal = false;
    bool right_signal = false;
    bool high_beam = false;
    bool low_beam = false;
    bool emergency_light = false;
    uint32_t horn = 0;
    uint32_t wiper = 0;
    bool manual_brake = false;
    uint32_t message_source = 2;
    uint32_t perception_id = 7;
    bool trailer_valid = false;
    double trailer_angle = 0.0;
    uint32_t towing = 1;
    double weight = 15000.0;
    std::string vehicle_name = "leader";
    double motor_torque = 120.0;
    double brake_pedal = 8.0;
    double steer_deg = 1.0;
    double length = 12.0;
    double width = 2.5;
    bool with_prediction = true;
    bool prediction_spike = false;
    bool prediction_reverse = false;
    double prediction_first_relative_time = 0.0;
    double prediction_time_step = -1.0;
    bool with_v2v = false;
    bool with_v2v_acceleration = true;
    double v2v_acc = 0.0;
    double v2v_speed = 10.0;
    double v2v_time_offset = 0.0;
    bool use_container_pose = false;
  };

  void SetUp() override {
    ASSERT_TRUE(PlanningTestEnv::InitFlags());
    internal_ = std::make_shared<PlanningInternal>();
    LeadVehicle::Instance()->reset();
    LeadVehicle::Instance()->Init(internal_);
    TargetVehicle::Instance()->Reset();
    TargetVehicle::Instance()->Init(internal_);
    // Track() spins forever when dt stays 0 and the rollout limit is garbage.
    PurePursuiteControllerConfig pursuit;
    pursuit.set_enable(true);
    pursuit.set_nominal_v(2.5);
    pursuit.set_intergrate_n(2);
    pursuit.set_dt(0.1);
    pursuit.set_max_rollout_time(2.0);
    pursuit.set_lookahead_distance(5.0);
    pursuit.set_mean_filter_window(3);
    PurePursuitController::Instance()->Init(pursuit);
    saved_flags_ = CaptureFlags();
  }

  void TearDown() override { ApplyFlags(saved_flags_); }

  static RuntimeFlags CaptureFlags() {
    RuntimeFlags flags;
    flags.use_leader_history_data = FLAGS_use_leader_history_data;
    flags.use_quintic_curve_for_leader_vehicle =
        FLAGS_use_quintic_curve_for_leader_vehicle;
    flags.use_target_vehicle_history_data = FLAGS_use_target_vehicle_history_data;
    flags.use_lane_center_line_follow_social_vehicle =
        FLAGS_use_lane_center_line_follow_social_vehicle;
    flags.enable_direct_use_v2v_acceleration =
        FLAGS_enable_direct_use_v2v_acceleration;
    flags.use_utm_coordinate = FLAGS_use_utm_coordinate;
    return flags;
  }

  static void ApplyFlags(const RuntimeFlags& flags) {
    FLAGS_use_leader_history_data = flags.use_leader_history_data;
    FLAGS_use_quintic_curve_for_leader_vehicle =
        flags.use_quintic_curve_for_leader_vehicle;
    FLAGS_use_target_vehicle_history_data = flags.use_target_vehicle_history_data;
    FLAGS_use_lane_center_line_follow_social_vehicle =
        flags.use_lane_center_line_follow_social_vehicle;
    FLAGS_enable_direct_use_v2v_acceleration =
        flags.enable_direct_use_v2v_acceleration;
    FLAGS_use_utm_coordinate = flags.use_utm_coordinate;
  }

  // TruckStateProvider::Init reloads gflags, so flags are restored afterwards.
  static bool ApplyEgo(const LeaderSample& sample, const RuntimeFlags& flags) {
    PlanningTestEnv::SetSimTime(sample.t);
    ATruckStateHelper::Ego ego;
    ego.x = sample.ego_x;
    ego.y = sample.ego_y;
    ego.heading = sample.ego_heading;
    ego.speed = sample.ego_speed;
    ego.timestamp = sample.t;
    if (!ATruckStateHelper::Apply(ego)) {
      return false;
    }
    ApplyFlags(flags);
    PlanningTestEnv::SetSimTime(sample.t);
    return true;
  }

  static int ReservedLeaderId(const pnc::PlatoonState& state) {
    // 99990-99999 is reserved: slot = 99990 + vehicle_pos - 1.
    if (!state.has_vehicle_pos()) {
      return 99990;
    }
    return 99990 + state.vehicle_pos() - 1;
  }

  static pnc::PlatoonState MakePlatoonState(const LeaderSample& sample) {
    pnc::PlatoonState state;
    state.mutable_header()->set_timestamp_sec(sample.t);
    if (sample.has_vehicle_pos) {
      state.set_vehicle_pos(sample.vehicle_pos);
    }
    state.set_vehicle_id("ego");
    state.set_state(pnc::PlatoonState::FOLLOW_PLATOONING);
    return state;
  }

  static pnc::LeadVehicles MakeLeadVehicles(const LeaderSample& sample) {
    pnc::LeadVehicles leads;
    if (sample.with_header) {
      if (sample.with_header_timestamp) {
        leads.mutable_header()->set_timestamp_sec(sample.t);
        leads.mutable_header()->set_lidar_timestamp(
            static_cast<uint64_t>(sample.t * 1e9));
      }
    }
    if (sample.use_container_pose) {
      leads.mutable_localization_pose()->set_x(sample.ego_x);
      leads.mutable_localization_pose()->set_y(sample.ego_y);
      leads.mutable_localization_pose()->set_theta(sample.ego_heading);
    } else if (sample.has_localization_pose) {
      leads.mutable_localization_pose()->set_x(sample.localization_pose_x);
      leads.mutable_localization_pose()->set_y(sample.localization_pose_y);
      leads.mutable_localization_pose()->set_theta(
          sample.localization_pose_theta);
    }
    if (!sample.with_leader) {
      return leads;
    }
    pnc::LeadVehicle* leader = leads.add_lead_vehicles();
    leader->set_id(sample.id);
    leader->mutable_position()->set_x(sample.lead_x);
    leader->mutable_position()->set_y(sample.lead_y);
    leader->mutable_position()->set_theta(sample.lead_theta);
    leader->set_speed(sample.lead_speed);
    leader->set_accelerate(sample.lead_acc);
    leader->set_length(sample.length);
    leader->set_width(sample.width);
    leader->set_message_source(sample.message_source);
    leader->set_perception_id(sample.perception_id);
    leader->set_tralier_valid(sample.trailer_valid);
    leader->set_tralier_angle(sample.trailer_angle);
    leader->mutable_vehicle_config()->set_towing(sample.towing);
    leader->mutable_vehicle_config()->set_weight(sample.weight);
    leader->mutable_vehicle_config()->set_vehicle_id(sample.vehicle_name);
    leader->mutable_throttle_info()->set_motor_torque_actual(sample.motor_torque);
    leader->mutable_brake_info()->set_pedal_actual(sample.brake_pedal);
    leader->mutable_steer_info()->set_steer_angle_actual(sample.steer_deg);
    auto* body = leader->mutable_vehicle_body_info();
    body->set_left_turn_signal(sample.left_signal);
    body->set_right_turn_signal(sample.right_signal);
    body->set_high_beam_signal(sample.high_beam);
    body->set_low_beam_signal(sample.low_beam);
    body->set_emergency_light_signal(sample.emergency_light);
    body->set_horn(sample.horn);
    body->set_wiper(sample.wiper);
    body->set_manual_emergency_brake(sample.manual_brake);
    if (sample.with_prediction) {
      AddPrediction(leader, sample);
    }
    return leads;
  }

  static void AddPrediction(pnc::LeadVehicle* leader, const LeaderSample& sample) {
    const double dt = sample.prediction_time_step >= 0.0
                          ? sample.prediction_time_step
                          : (sample.prediction_spike ? 0.1 : 1.0);
    // Reverse case: the first point sits behind the leader and the next
    // segment runs forward through it, so the stationary connector can match.
    const double forward = sample.prediction_spike ? 80.0 : 10.0;
    // First point behind the leader, then a forward segment through it.
    const double xs[3] = {
        sample.prediction_reverse ? sample.lead_x - 6.0 : sample.lead_x,
        sample.prediction_reverse ? sample.lead_x + 4.0 : sample.lead_x + forward,
        sample.prediction_reverse ? sample.lead_x + 14.0 : sample.lead_x + 2.0 * forward};
    for (int i = 0; i < 3; ++i) {
      auto* point = leader->add_prediction_trajectory();
      point->set_relative_time(sample.prediction_first_relative_time + dt * i);
      point->set_v(sample.lead_speed);
      point->set_a(sample.lead_acc);
      point->set_da(0.0);
      point->mutable_path_point()->set_x(xs[i]);
      point->mutable_path_point()->set_y(sample.lead_y);
      point->mutable_path_point()->set_z(0.0);
      point->mutable_path_point()->set_theta(sample.lead_theta);
    }
  }

  static pnc::Localization MakeV2v(const LeaderSample& sample) {
    pnc::Localization v2v;
    if (!sample.with_v2v) {
      return v2v;
    }
    v2v.mutable_header()->set_timestamp_sec(sample.t + sample.v2v_time_offset);
    if (sample.with_v2v_acceleration) {
      v2v.mutable_linear_acceleration()->set_x(sample.v2v_acc);
    }
    v2v.mutable_linear_velocity()->set_x(sample.v2v_speed);
    return v2v;
  }

  static void PushLeader(const LeaderSample& sample, const RuntimeFlags& flags) {
    ASSERT_TRUE(ApplyEgo(sample, flags));
    LeadVehicle::Instance()->UpdateInfo(
        sample.t, MakeLeadVehicles(sample), MakePlatoonState(sample),
        MakeV2v(sample));
  }

  // Straight vehicle-frame center line. Lane type is set so DistanceToTurn
  // does not treat an uninitialized type as a junction.
  static ReferenceLine StraightLane(const std::string& id, double x0, double x1,
                                    double y, double step) {
    std::vector<pnc::PathPoint> points;
    for (double x = x0; x <= x1; x += step) {
      pnc::PathPoint point;
      point.set_x(x);
      point.set_y(y);
      point.set_theta(0.0);
      point.set_s(x - x0);
      points.push_back(point);
    }
    ReferenceLine line;
    line.set_path_points(points);
    line.set_id(id);
    line.set_lane_type(pnc::LaneType::LAT_NORMA);
    return line;
  }

  // Documented headway: T_base = clamp(cfg) + 1.2, zero at or under 10 kph,
  // else T_base - 0.01*v. Real headway subtracts d_min/v above 10 kph.
  static double ExpectedTimeHeadway(double speed_mps, double cfg_headway,
                                    bool toll_gate, double v2v_extra) {
    const double v_kph =
        std::min(90.0, std::max(0.0, speed_mps * 3.6));
    const double base =
        std::min(FLAGS_max_following_time_headway,
                 std::max(FLAGS_min_following_time_headway, cfg_headway)) +
        1.2;
    const double time_headway = v_kph > 10.0 ? base - 0.01 * v_kph : 0.0;
    double min_distance = FLAGS_default_following_safe_distance;
    if (toll_gate) {
      min_distance += FLAGS_toll_gate_following_safe_distance_extra;
    }
    min_distance += FLAGS_test_emergency_brake_safe_distance;
    double real = 0.0;
    if (v_kph < 10.0) {
      real = 0.0;
    } else {
      real = time_headway - min_distance / (v_kph / 3.6);
    }
    return std::max(real, std::min(real + v2v_extra,
                                   FLAGS_max_following_time_headway));
  }

  static double ExpectedMinDistance(bool toll_gate) {
    double min_distance = FLAGS_default_following_safe_distance;
    if (toll_gate) {
      min_distance += FLAGS_toll_gate_following_safe_distance_extra;
    }
    return min_distance + FLAGS_test_emergency_brake_safe_distance;
  }

  static pnc::PerceptionObstacle MakePerception(
      int id, double x, double y, double theta,
      pnc::PerceptionObstacle::Type type,
      pnc::PerceptionObstacle::SubType sub_type, double speed) {
    pnc::PerceptionObstacle perception;
    perception.set_id(id);
    perception.set_type(type);
    perception.set_sub_type(sub_type);
    perception.mutable_position()->set_x(x);
    perception.mutable_position()->set_y(y);
    perception.set_heading(theta);
    perception.mutable_velocity()->set_x(speed * std::cos(theta));
    perception.mutable_velocity()->set_y(speed * std::sin(theta));
    perception.mutable_acceleration()->set_x(0.0);
    perception.mutable_acceleration()->set_y(0.0);
    perception.set_length(6.0);
    perception.set_width(2.5);
    perception.set_height(3.0);
    perception.set_is_debug_obstacle(1);
    return perception;
  }

  static pnc::Trajectory StraightTrajectory(double x, double y, double speed) {
    pnc::Trajectory trajectory;
    for (int i = 0; i < 4; ++i) {
      auto* point = trajectory.add_trajectory_point();
      point->set_relative_time(0.5 * i);
      point->set_v(speed);
      point->set_a(0.0);
      point->set_da(0.0);
      point->mutable_path_point()->set_x(x + speed * 0.5 * i);
      point->mutable_path_point()->set_y(y);
      point->mutable_path_point()->set_z(0.0);
      point->mutable_path_point()->set_theta(0.0);
      point->mutable_path_point()->set_s(speed * 0.5 * i);
    }
    return trajectory;
  }

  std::shared_ptr<PlanningInternal> internal_;
  RuntimeFlags saved_flags_;
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_PLT_PLATOON_FIXTURE_H_
