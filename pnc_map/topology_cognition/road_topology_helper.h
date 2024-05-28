/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PNC_MAP_TOPOLOGY_COGNITION_ROAD_TOPOLOGY_HELPER_H_
#define PNC_MAP_TOPOLOGY_COGNITION_ROAD_TOPOLOGY_HELPER_H_

#include <unordered_map>
#include <string>
#include <vector>

#include "common/design_pattern/singleton.h"

namespace deepway {
namespace planning {

struct OverlapInfo { 
  enum Type {
    kNoOverlap = 0,
    kSplit,
    KMerge,
    KCross,
  };

  OverlapInfo(
      const std::string& _id, const double _start_s, 
      const double _end_s, const Type& _type)
      : id(_id)
      , start_s(_start_s)
      , end_s(_end_s)
      , type(_type) {}
  std::string id;
  double start_s;
  double end_s;
  Type type;
};

typedef std::unordered_map<std::string, std::vector<OverlapInfo>> RoadTopology;

class RoadTopologyHelper {
 public:
  void clear();

  void insert(
      const std::string& id_1, const double lane_length_1,
      const double start_s_1, const double end_s_1, 
      const std::string& id_2, const double lane_length_2,
      const double start_s_2, const double end_s_2);

  bool IsOverlap(
      const std::string& id_1, const std::string& id_2);

  bool HasOverlap(const std::string& id);

  bool HasOverlap(const std::string& id, const double s);

  std::vector<std::string> GetOverlapLaneIds(
      const std::string& id);

  std::vector<std::string> GetOverlapLaneIds(
      const std::string& id, const double s);

  OverlapInfo::Type OverlapType(
      const std::string& id_1, const std::string& id_2);

  void DistanceIntoOverlap(
      const std::string& id, const double s, 
      double* const backward, double* const forward);

  void DistanceOutOverlap(
      const std::string& id, const double s, 
      double* const backward, double* const forward);

  std::vector<double> OverlapInfoRange(const std::string& id);

  RoadTopology road_topology() const;

 private:
  void insert(
      const std::string& id,
      const double start_s, const double end_s,
      const std::string& overlap_id, 
      const OverlapInfo::Type& type);

  OverlapInfo::Type OverlapType(
      const double lane_length, const double start_s, const double end_s);

  bool HasOverlap(
      const std::string& id, 
      const std::vector<OverlapInfo>& overlap_infos);

 private:
  RoadTopology road_topology_;

 private:
  RoadTopologyHelper() {}
  DECLARE_SINGLETON(RoadTopologyHelper)

};

}  // namespace planning
}  // namespace deepway

#endif // PNC_MAP_TOPOLOGY_COGNITION_ROAD_TOPOLOGY_HELPER_H_