/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_UTIL_TRUCK_HELPER_H_
#define COMMON_UTIL_TRUCK_HELPER_H_

#include <cmath>

#include "common/math/vec2d.h"
#include "common/math/box2d.h"
#include "pnc_point.pb.h"
#include "common/truck_config/truck_config_provider.h"

namespace deepway {
namespace pnc {

class TruckHelper {
 public:
  TruckHelper() = delete;
  ~TruckHelper() = default;

  static Vec2d TractorCenter(const PathPoint& pt) {
    const TruckConfig& truck_config = TruckConfigProvider::GetConfig();
    const double rear_axle_to_center = truck_config.tractor_config().rear_axle_to_center();
    double x = pt.x() + rear_axle_to_center * std::cos(pt.theta());
    double y = pt.y() + rear_axle_to_center * std::sin(pt.theta());
    return {x, y};
  }

  static Vec2d TractorCenter(const double _x, const double _y, const double _theta) {
    const TruckConfig& truck_config = TruckConfigProvider::GetConfig();
    const double rear_axle_to_center = truck_config.tractor_config().rear_axle_to_center();
    double x = _x + rear_axle_to_center * std::cos(_theta);
    double y = _y + rear_axle_to_center * std::sin(_theta);
    return {x, y};
  }

  static Vec2d TrailerCenter(
      const double _x, const double _y, 
      const double _theta, const double trailer_theta) {
    const TruckConfig& truck_config = TruckConfigProvider::GetConfig();
    const double tractor_rear_axle_to_hitch = truck_config.tractor_rear_axle_to_hitch();
    const double hitch_x = _x - tractor_rear_axle_to_hitch * std::cos(_theta);
    const double hitch_y = _y - tractor_rear_axle_to_hitch * std::sin(_theta);

    // const double front_axle_to_center = truck_config.trailer_config().front_axle_to_center();
    double x = hitch_x - tractor_rear_axle_to_hitch * std::cos(trailer_theta);
    double y = hitch_y - tractor_rear_axle_to_hitch * std::sin(trailer_theta);
    return {x, y};
  }

  static Vec2d TrailerCenter(const PathPoint& pt) {
    const TruckConfig& truck_config = TruckConfigProvider::GetConfig();
    const double tractor_rear_axle_to_hitch = truck_config.tractor_rear_axle_to_hitch();
    const double hitch_x = pt.x() - tractor_rear_axle_to_hitch * std::cos(pt.theta());
    const double hitch_y = pt.y() - tractor_rear_axle_to_hitch * std::sin(pt.theta());

    // const double front_axle_to_center = truck_config.trailer_config().front_axle_to_center();
    double x = hitch_x - tractor_rear_axle_to_hitch * std::cos(pt.theta_sub());
    double y = hitch_y - tractor_rear_axle_to_hitch * std::sin(pt.theta_sub());
    return {x, y};
  }

  static Box2d TractorBox(const PathPoint& pt) {
    const TruckConfig& truck_config = TruckConfigProvider::GetConfig();
    const double rear_axle_to_center = truck_config.tractor_config().rear_axle_to_center();
    static const double tractor_length = truck_config.tractor_config().length();
    static const double tractor_width = truck_config.tractor_config().width();
    double x = pt.x() + rear_axle_to_center * std::cos(pt.theta());
    double y = pt.y() + rear_axle_to_center * std::sin(pt.theta());
    return Box2d(x, y, pt.theta(), tractor_length, tractor_width);
  }

  static Box2d TrailerBox(const PathPoint& pt) {
    const TruckConfig& truck_config = TruckConfigProvider::GetConfig();
    const double tractor_rear_axle_to_hitch = truck_config.tractor_rear_axle_to_hitch();
    const double hitch_x = pt.x() - tractor_rear_axle_to_hitch * std::cos(pt.theta());
    const double hitch_y = pt.y() - tractor_rear_axle_to_hitch * std::sin(pt.theta());

    const double front_axle_to_center = truck_config.trailer_config().front_axle_to_center();
    double x = hitch_x - front_axle_to_center * std::cos(pt.theta_sub());
    double y = hitch_y - front_axle_to_center * std::sin(pt.theta_sub());

    static const double trailer_length = truck_config.trailer_config().length();
    static const double trailer_width = truck_config.trailer_config().width();
    return Box2d(x, y, pt.theta_sub(), trailer_length, trailer_width);
  }

  static Box2d TractorTrailerBox(const PathPoint& pt) {
    const TruckConfig& truck_config = TruckConfigProvider::GetConfig();
    const double a = truck_config.trailer_config().back_edge_to_center();
    const double b = truck_config.trailer_config().front_axle_to_center();
    const double c = truck_config.tractor_rear_axle_to_hitch() +
                     truck_config.tractor_config().rear_axle_to_center();
    const double d = truck_config.tractor_config().front_edge_to_center();
    const double trailer_center_to_tractor_trailer_center =
        0.5 * (b + c + d - a);
    const double tractor_trailer_center_to_hitch =
        b - trailer_center_to_tractor_trailer_center;

    const double hitch_x = pt.x() - truck_config.tractor_rear_axle_to_hitch() *
                                        std::cos(pt.theta());
    const double hitch_y = pt.y() - truck_config.tractor_rear_axle_to_hitch() *
                                        std::sin(pt.theta());

    double center_x = hitch_x - tractor_trailer_center_to_hitch * std::cos(pt.theta());
    double center_y = hitch_y - tractor_trailer_center_to_hitch * std::sin(pt.theta());

    double length = a + b + c + d;
    double width = std::max(truck_config.tractor_config().width(),
                            truck_config.trailer_config().width());
    return Box2d(center_x, center_y, pt.theta(), length, width);
  }

  static bool IsTruckStateValid(const TruckState& truck_state) {
    const auto& tractor_state = truck_state.tractor_state();
    if (std::isnan(tractor_state.x()) || std::isnan(tractor_state.y()) ||
        std::isnan(tractor_state.z()) || std::isnan(tractor_state.heading()) ||
        std::isnan(tractor_state.kappa()) ||
        std::isnan(tractor_state.linear_velocity()) ||
        std::isnan(tractor_state.linear_acceleration()) ||
        std::isnan(tractor_state.center_x()) ||
        std::isnan(tractor_state.center_y())) {
      return false;
    }

    if (truck_state.trailer_state_valid()) {
      const auto& trailer_state = truck_state.trailer_state();
      if (std::isnan(trailer_state.x()) || std::isnan(trailer_state.y()) ||
          std::isnan(trailer_state.z()) || std::isnan(trailer_state.heading()) ||
          std::isnan(trailer_state.center_x()) ||
          std::isnan(trailer_state.center_y())) {
        return false;
      }
    }
    return true;
  }

};

} //namespace pnc
} //namespace deepway

#endif // COMMON_UTIL_TRUCK_HELPER_H_