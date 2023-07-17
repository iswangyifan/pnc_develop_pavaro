/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_SPEED_SPEED_DATA_H_
#define PLANNING_COMMON_SPEED_SPEED_DATA_H_

#include <vector>

#include "pnc_point.pb.h"

namespace deepway {
namespace planning {

class SpeedData : public std::vector<pnc::SpeedPoint> {
 public:
  SpeedData() = default;
  ~SpeedData() = default;

  explicit SpeedData(std::vector<pnc::SpeedPoint> speed_points);

  void AppendSpeedPoint(const double t, const double s, const double v, 
                        const double a, const double da);
  
  bool EvaluateByTime(const double t, 
                      pnc::SpeedPoint* const speed_point) const;
  
  bool EvaluateByS(const double s,
                   pnc::SpeedPoint* const speed_point) const;

  double TotalTime() const;

  double TotalLength() const;
  
  std::string DebugString() const;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_COMMON_SPEED_SPEED_DATA_H_