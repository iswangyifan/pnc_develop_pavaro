#include "support/a_truck_state_helper.h"

#include <cmath>

#include "common/file/file.h"
#include "common/truck_state/truck_state_provider.h"
#include "planning_config.pb.h"
#include "support/planning_test_env.h"

namespace deepway {
namespace planning {
namespace test {

pnc::Localization ATruckStateHelper::MakeLocalization(const Ego& ego) {
  pnc::Localization loc;
  loc.mutable_header()->set_timestamp_sec(ego.timestamp);
  loc.mutable_position()->set_x(ego.x);
  loc.mutable_position()->set_y(ego.y);
  loc.mutable_position()->set_z(0.0);
  loc.set_heading(ego.heading);
  loc.mutable_linear_velocity()->set_x(ego.speed);
  loc.mutable_linear_acceleration()->set_x(0.0);
  loc.mutable_angular_velocity()->set_z(ego.yaw_rate);
  auto* q = loc.mutable_orientation();
  q->set_qx(0.0);
  q->set_qy(0.0);
  q->set_qz(std::sin(ego.heading / 2.0));
  q->set_qw(std::cos(ego.heading / 2.0));
  loc.mutable_eular_angles()->set_x(ego.heading);
  loc.mutable_eular_angles()->set_y(0.0);
  loc.mutable_eular_angles()->set_z(0.0);
  loc.mutable_gloal_localize()->set_x(ego.x);
  loc.mutable_gloal_localize()->set_y(ego.y);
  loc.mutable_gloal_localize()->set_theta(ego.heading);
  loc.set_global_state(pnc::AHRS_FUSE_ALL_GOOD);
  return loc;
}

pnc::ChassisInfo ATruckStateHelper::MakeChassis(const Ego& ego) {
  pnc::ChassisInfo chassis;
  chassis.mutable_gear_info()->mutable_header()->set_timestamp_sec(ego.timestamp);
  chassis.mutable_gear_info()->set_gearbox_actual(pnc::GearPosition::GEAR_D);
  chassis.mutable_steer_info()->mutable_header()->set_timestamp_sec(ego.timestamp);
  chassis.mutable_steer_info()->set_steer_angle_actual(0.0);
  chassis.mutable_brake_info()->mutable_header()->set_timestamp_sec(ego.timestamp);
  chassis.mutable_throttle_info()->mutable_header()->set_timestamp_sec(ego.timestamp);
  chassis.mutable_vehicle_speed_info()->mutable_header()->set_timestamp_sec(
      ego.timestamp);
  chassis.mutable_vehicle_speed_info()->set_speed(ego.speed);
  chassis.mutable_vehicle_body_info()->mutable_header()->set_timestamp_sec(
      ego.timestamp);
  chassis.mutable_vehicle_body_info()->set_is_trailer_jointed(ego.trailer_jointed);
  return chassis;
}

pnc::TrailerDetection ATruckStateHelper::MakeTrailer(const Ego& ego) {
  pnc::TrailerDetection trailer;
  trailer.mutable_header()->set_timestamp_sec(ego.timestamp);
  trailer.set_valid(ego.trailer_valid);
  trailer.set_theta(ego.trailer_theta);
  return trailer;
}

bool ATruckStateHelper::Apply(const Ego& ego) {
  if (!PlanningTestEnv::InitFlags()) {
    return false;
  }
  PlanningConfig config;
  if (!pnc::File::GetProtoConfig(PlanningTestEnv::PlanningConfigPath(),
                                 &config) ||
      !config.has_truck_state_config()) {
    return false;
  }
  pnc::TruckStateProvider::Init(config.truck_state_config());
  return pnc::TruckStateProvider::Update(MakeLocalization(ego),
                                         MakeChassis(ego), MakeTrailer(ego));
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
