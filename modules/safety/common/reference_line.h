/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_COMMON_REFERENCE_LINE_H_
#define SAFETY_COMMON_REFERENCE_LINE_H_

#include <vector>

#include "pnc_point.pb.h"

namespace deepway {
namespace safety {

struct ReferenceLine {
  enum Type {
    kLANE = 0,
    kLEADVEHICLE = 1,
    kSOCIALVEHICLE = 2,    
  };

  int id;
  std::vector<pnc::Point2D> reference_points;
  double length;
  std::vector<pnc::Point2D> overlape_points;
  int type;
  int turn_signal;
  pnc::Point2D turn_point;
  double turn_theta;
};

struct ReferenceLines {
  double timestamp;
  std::vector<ReferenceLine> reference_lines;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_COMMON_REFERENCE_LINE_H_