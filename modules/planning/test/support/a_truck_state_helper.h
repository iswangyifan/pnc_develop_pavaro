#ifndef PLANNING_TEST_SUPPORT_A_TRUCK_STATE_HELPER_H_
#define PLANNING_TEST_SUPPORT_A_TRUCK_STATE_HELPER_H_

#include "chassis.pb.h"
#include "localization.pb.h"
#include "trailer_detection.pb.h"

namespace deepway {
namespace planning {
namespace test {

// Builds synthetic ego inputs and pushes them through TruckStateProvider, so
// tests of common/ code can set speed / trailer state without a replay.
class ATruckStateHelper {
 public:
  struct Ego {
    double x = 0.0;
    double y = 0.0;
    double heading = 0.0;
    double speed = 0.0;
    double yaw_rate = 0.0;
    double timestamp = 100.0;
    bool trailer_jointed = false;
    double trailer_theta = 0.0;
    bool trailer_valid = false;
  };

  static pnc::Localization MakeLocalization(const Ego& ego);
  static pnc::ChassisInfo MakeChassis(const Ego& ego);
  static pnc::TrailerDetection MakeTrailer(const Ego& ego);

  // Loads flags, inits TruckStateProvider from planning.pb.txt, feeds one
  // frame. Safe to call repeatedly.
  static bool Apply(const Ego& ego);
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_A_TRUCK_STATE_HELPER_H_
