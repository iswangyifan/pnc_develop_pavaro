/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_SPEED_SPEED_POINT_H_
#define PLANNING_COMMON_SPEED_SPEED_POINT_H_

namespace deepway {
namespace planning {

class STPoint final {
 public:
  STPoint() = default;
  ~STPoint() = default;
  STPoint(const double s, const double t) 
      : s_(s)
      , t_(t) {}

  double s() const { return s_; }
  double t() const { return t_; }
  void set_s(const double s) { s_ = s; }
  void set_t(const double t) { t_ = t; }

 private:
  double s_ = 0.0;
  double t_ = 0.0;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_COMMON_SPEED_SPEED_POINT_H_