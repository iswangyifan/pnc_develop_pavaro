/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_DECIDERS_EUDM_RSS_CHECKER_RSS_CHECKER_H_
#define PLANNING_TASKS_DECIDERS_EUDM_RSS_CHECKER_RSS_CHECKER_H_

#include <vector>

namespace deepway {
namespace planning {

class RssChecker {
 public:
  enum LongitudinalDirection { Front = 0, Rear };
  enum LateralDirection { Left = 0, Right };
  enum class LongitudinalViolateType { Legal = 0, TooFast, TooSlow };

  struct RssConfig {
    double response_time = 0.1;
    double longitudinal_acc_max = 2.0;
    double longitudinal_brake_min = 4.0;
    double longitudinal_brake_max = 5.0;
    double lateral_acc_max = 1.0;
    double lateral_brake_min = 1.0;
    double lateral_brake_max = 1.0;
    double lateral_miu = 0.5;

    RssConfig() {}
    RssConfig(const double _response_time,
              const double _longitudinal_acc_max,
              const double _longitudinal_brake_min,
              const double _longitudinal_brake_max,
              const double _lateral_acc_max,
              const double _lateral_brake_min,
              const double _lateral_brake_max,
              const double _lateral_miu)
        : response_time(_response_time),
          longitudinal_acc_max(_longitudinal_acc_max),
          longitudinal_brake_min(_longitudinal_brake_min),
          longitudinal_brake_max(_longitudinal_brake_max),
          lateral_acc_max(_lateral_acc_max),
          lateral_brake_min(_lateral_brake_min),
          lateral_brake_max(_lateral_brake_max),
          lateral_miu(_lateral_miu) {}
  };

  // Simple Frenet state: (s, v_s) for longitudinal, (d, v_d) for lateral.
  struct RssFrenetState {
    double s = 0.0;    // longitudinal position
    double v_s = 0.0;  // longitudinal velocity
    double d = 0.0;    // lateral position
    double v_d = 0.0;  // lateral velocity
  };

  // Vehicle parameters needed for RSS distance correction.
  struct RssVehicleParams {
    double length = 0.0;
    double width = 0.0;
    double d_cr = 0.0;  // distance from vehicle center to rear axle
  };

  // ---------- core RSS calculations ----------

  static bool CalculateSafeLongitudinalDistance(
      const double ego_vel, const double other_vel,
      const LongitudinalDirection& direction, const RssConfig& config,
      double* distance);

  static bool CalculateSafeLateralDistance(
      const double ego_vel, const double other_vel,
      const LateralDirection& direction, const RssConfig& config,
      double* distance);

  static bool CalculateSafeLongitudinalVelocity(
      const double other_vel, const LongitudinalDirection& direction,
      const double& lon_distance_abs, const RssConfig& config,
      double* ego_vel_low, double* ego_vel_upp);

  static bool CalculateRssSafeDistances(
      const std::vector<double>& ego_vels,
      const std::vector<double>& other_vels,
      const LongitudinalDirection& lon_direct,
      const LateralDirection& lat_direct, const RssConfig& config,
      std::vector<double>* safe_distances);

  // ---------- RSS checks ----------

  // Lightweight check: only uses Frenet positions and velocities.
  static bool RssCheck(const RssFrenetState& ego_fs,
                       const RssFrenetState& other_fs,
                       const RssConfig& config, bool* is_safe);

  // Full check with vehicle dimensions, returns longitudinal violation info.
  static bool RssCheck(const RssFrenetState& ego_fs,
                       const RssFrenetState& other_fs,
                       const RssVehicleParams& ego_params,
                       const RssVehicleParams& other_params,
                       const RssConfig& config, bool* is_safe,
                       LongitudinalViolateType* lon_type,
                       double* rss_vel_low, double* rss_vel_up);
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_DECIDERS_EUDM_RSS_CHECKER_RSS_CHECKER_H_