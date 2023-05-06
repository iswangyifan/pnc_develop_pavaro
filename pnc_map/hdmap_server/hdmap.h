/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include <unordered_map>
#include <vector>

#include "common/math/vec2d.h"

namespace deepway {
namespace pnc_map {

struct Lane {
  int id;
  std::vector<deepway::pnc::Vec2d> left_boundary;
  std::vector<deepway::pnc::Vec2d> right_boundary;
  std::vector<deepway::pnc::Vec2d> center_line;
  int left_id = -1;
  int right_id = -1;
  std::vector<int> successor_ids;
  std::vector<int> predecessor_ids;
};

struct HDMap {
  // hdmap data
  std::vector<Lane> hdmap_lanes;
  std::unordered_map<int,Lane> hdmap_lanes_map;

  //  origin data
  std::unordered_map<int, deepway::pnc::Vec2d> points_map;
  std::unordered_map<int, std::vector<int>> lines_map;
  std::unordered_map<int, std::vector<int>> lanes_map;  // left right
};

}  // namespace pnc_map
}  // namespace deepway