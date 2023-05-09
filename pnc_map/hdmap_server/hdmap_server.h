/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_PNCMAP_MAPSERVER_H_
#define PLANNING_PNCMAP_MAPSERVER_H_

#include <memory>
#include <vector>

#include "pnc_map/hdmap_server/hdmap.h"
#include "tinyxml.h"

namespace deepway {
namespace pnc_map {

class HDMapServer {
 public:
  HDMapServer() { hdmap_ = std::make_shared<HDMap>(); };
  ~HDMapServer() = default;

  bool LoadHDMap(const char* file_path);
  bool UpdateHDMap();
  std::shared_ptr<HDMap> const GetHDMap() { return hdmap_; }
  int GetNearestLaneId(double x, double y, double theta, int id = -1);
  std::vector<int> GetSuccessorIds(int id);

 private:
  void UpdateLanesRelation();
  void ReSampleBoundaryAndCenterLine();

 private:
  std::shared_ptr<HDMap> hdmap_;
};

}  // namespace pnc_map
}  // namespace deepway

#endif