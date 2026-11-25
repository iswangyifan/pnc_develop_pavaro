/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_TRUCK_STATE_PROVIDER_H_
#define COMMON_TRUCK_STATE_PROVIDER_H_

#include <algorithm>
#include <array>
#include <cstdint>
#include <string>

#include "chassis.pb.h"
#include "common/data_manager/data_manager.h"
#include "common/design_pattern/singleton.h"
#include "common/filter/mean_filter.h"
#include "common/math/interpolation_2d.h"
#include "common/truck_config/truck_config_provider.h"
#include "localization.pb.h"
#include "trailer_detection.pb.h"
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
      const ChassisInfo& chassis_info,
      const TrailerDetection& trailer_detection);

  static const TruckState& GetTruckState();
  static const TractorState tractor_state();

  static const LocalizePose localize_pose();
  static const LocalizePose global_localize_pose();
  static const LocalizePose utm_localize_pose();
  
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
  static const double steering_angle();
  static const double mass();
  static const double timestamp();
   
  static const bool is_trailer_jointed();
  static const bool trailer_state_valid();
  static const TrailerState trailer_state();
  static const double trailer_x();
  static const double trailer_y();
  static const double trailer_heading();
  static const double GetComfortableAcceleration();
  static const double GetMaxAcceleration();
  // 只查车速-载重表，不含控制写回的 max_acceleration_
  static const double GetMaxAccelerationCapacity();
  static const double GetMaxDeceleration();

  static bool UpdateMaxAcceleration(const double value);
  static bool UpdateMaxDeceleration(const double value);

  static bool UpdateVehicleMass(const double mass);

  // Towing setting from the ego HMI config: 1 towing, 2 not towing, others
  // unknown. When known it decides trailer_jointed instead of the chassis
  // signal, which stays 1 on solo tractors (L4-46255).
  static void SetHmiTowing(const uint32_t towing);

 private:
  static bool ConstructFromLocalization(
      const Localization& localization, const ChassisInfo& chassis_info);
  static bool ConstructFromChassis(const ChassisInfo& chassis_info);
  static double SmoothTrailerHeadingWithKalman(const double trailer_heading);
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
  // Last towing setting from the HMI config, 0 until received
  static uint32_t hmi_towing_;
  static bool towing_mismatch_;

  // localize
  static LocalizePose utm_localize_pose_;
  static LocalizePose global_localize_pose_;
  static LocalizePose localize_pose_;
  static LocalizePose last_localize_pose_;
  static Interpolation2D acceleration_capacity_scheduler_;

  // 速度跳变过滤：3点中值 + 底盘车速交叉校验
  static std::array<double, 3> speed_median_buffer_;
  static int speed_median_count_;
  static double last_filtered_speed_;

  static double max_acceleration_;
  static double max_deceleration_; 

  DISALLOW_COPY_AND_ASSIGN(TruckStateProvider)
};

} // namespace pnc
} // namespace deepway


#endif // COMMON_TRUCK_STATE_PROVIDER_H_