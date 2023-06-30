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

  static std::shared_ptr<HDMapServer> GetInstance() {
    static auto instance = std::make_shared<HDMapServer>();
    return instance;
  }
  bool InitHDMap(const char* file_path);

  std::shared_ptr<HDMap> const GetHDMap() { return hdmap_; }
  int GetNearestLaneId(double x, double y, double theta, int id = -1);
  const Lane& GetNearestLane(double x, double y, double theta, int id = -1);
  const std::vector<int>& GetSuccessorIds(int id);
  const std::vector<int>& GetPredecessorIds(int id);
  int GetLeftId(int id);
  int GetRightId(int id);
  const Lane& GetLane(int id);

 private:
  bool LoadHDMap(const char* file_path);
  bool UpdateHDMap();
  void UpdateLanesRelation();
  void ReSampleBoundaryAndCenterLine();

 private:
  std::shared_ptr<HDMap> hdmap_;
  std::vector<int> empty_;
};

}  // namespace pnc_map
}  // namespace deepway

#endif