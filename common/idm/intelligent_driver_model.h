/******************************************************************************
 * Copyright 2024 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef COMMON_IDM_INTELLIGENT_DRIVER_MODEL_H_
#define COMMON_IDM_INTELLIGENT_DRIVER_MODEL_H_
namespace deepway {
namespace pnc {
class IntelligentDriverModel {
 public:
  struct Param {
    double kDesiredVelocity = 15.0;
    double kMinimumSpacing = 10.0;                  // s0
    double kDesiredHeadwayTime = 2.0;              // T
    double kAcceleration = 2.0;                    // a
    double kComfortableBrakingDeceleration = 1.0;  // b
    double kHardBrakingDeceleration = 4.0;
    int kExponent = 4;  // delta
  };

  struct LongitudinalState {
    double s{0.0};        // longitudinal distance
    double v{0.0};        // longitudinal speed
    double s_front{0.0};  // leading vehicle
    double v_front{0.0};
    LongitudinalState() {}
    LongitudinalState(const double s_, const double v_,
                      const double s_front_, const double v_front_)
        : s(s_), v(v_), s_front(s_front_), v_front(v_front_) {}
  };

  static bool GetIdmDesiredAcceleration(const Param &param,
                                        const LongitudinalState &cur_state,
                                        double *acc);
  static bool GetIIdmDesiredAcceleration(const Param &param,
                                         const LongitudinalState &cur_state,
                                         double *acc);
  static bool GetAccDesiredAcceleration(const Param &param,
                                        const LongitudinalState &cur_state,
                                        double *acc);
};
}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_IDM_INTELLIGENT_DRIVER_MODEL_H_