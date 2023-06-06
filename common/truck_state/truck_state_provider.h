/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_TRUCK_STATE_PROVIDER_H_
#define COMMON_TRUCK_STATE_PROVIDER_H_

#include <string>

#include "common/design_pattern/singleton.h"
#include "common/filter/mean_filter.h"
#include "common/truck_config/truck_config_provider.h"
#include "localization.pb.h"
#include "chassis.pb.h"
#include "truck_state.pb.h"
#include "vehicle_signal.pb.h"

namespace deepway {
namespace pnc {

class TruckStateProvider {
 public:
  static void Init(const TruckStateConfig& config);
  static void Clear();

  static bool Update(
      const Localization& localization,
      const Chassis& chassis,
      const double trailer_heading = 0,
      const bool trailer_state_valid = false);

  static const TruckState& GetTruckState();
  static const TractorState tractor_state();
  
  static const double tractor_x();
  static const double tractor_y();
  static const double tractor_heading();

  static const double roll();
  static const double pitch();
  static const double yaw();
  static const double kappa();
  static const double speed();
  static const double acceleration();
  static const double front_wheel_angle();
  static const double mass();
  static const double slope();
  static const double timestamp();
  static const DrivingMode driving_mode();
   
  static const bool is_trailer_jointed();
  static const bool trailer_state_valid();
  static const TrailerState trailer_state();
  static const double trailer_x();
  static const double trailer_y();
  static const double trailer_heading();

 private:
  static bool ConstructFromeLocalization(
      const Localization& localization, const Chassis& chassis);
  static bool ConstructFromeChassis(const Chassis& chassis);
  static double SmoothTrailerHeadingWithKalman(const double trailer_heading);
  static double SmoothTrailerHeadingOnlyChassis(const double trailer_heading);
  static void UpdataTrailerState(const double trailer_heading);
  static bool IsTruckGoStraight();
  static double CalculateTrailerHeadingWithTractor();

 private:
  static TruckState truck_state_;
  static TruckState last_truck_state_;
  // trailer heading in UTM coordinate
  static double last_trailer_heading_;
  // truck config
  static TruckConfig truck_config_;
  // kalmen filter config
  static TruckStateConfig truck_state_config_;
  // Covariance of current state belief dist
  static double p_;
  // mean filter
  static MeanFilter mean_filter_;
  // go straight count
  static double go_straight_distance_;
  static bool is_first_compute_;

  DISALLOW_COPY_AND_ASSIGN(TruckStateProvider)
};

} // namespace pnc
} // namespace deepway


#endif // COMMON_TRUCK_STATE_PROVIDER_H_