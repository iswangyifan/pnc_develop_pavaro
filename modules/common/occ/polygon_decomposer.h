/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#pragma once

#include "common/occ/type.h"
#include "occpnc_detection.pb.h"
#include "em_occ_obstacle.pb.h"
#include "occ_config.pb.h"
#include "common/math/box2d.h"
#include "common/math/line_segment2d.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/util/coordinate.h"

namespace deepway {
namespace pnc {
namespace occ {

class PolygonDecomposer {
 public:
  struct Node {
    OccPolygon poly;
    OBB box;
    std::unique_ptr<Node> left;
    std::unique_ptr<Node> right;
    bool leaf = true;
  };

 public:
  bool Init(const std::string& config_file);

  void Init(const pnc::OccConfig& config);

  void Process(
      const pnc::OccpncDetection& occ_input,
      std::vector<OBB>* const boxes_out);

  void Process(
      const pnc::EmOccObstacles& occ_input,
      std::vector<OBB>* const boxes_out);

 private:
  void TransformToEgoLoc(
      const pnc::OccpncDetection& occ_input,
      std::vector<OccPolygon>* const polygons);

  void TransformToEgoLoc(
      const pnc::EmOccObstacles& occ_input,
      std::vector<OccPolygon>* const polygons);

  std::unique_ptr<Node> BuildTree(
      const OccPolygon& poly,
      int depth = 0);

  OBB FitOBB(const OccPolygon& poly);

  OBB HybridFitOBB(const OccPolygon& poly);

  double ComputeHybridHeading(const OccPolygon& poly);

  double ComputePCAHeading(const OccPolygon& poly);

  double ComputeLongestEdgeHeading(const OccPolygon& poly);

  OccPolygon ClipPolygon(
      const OccPolygon& poly,
      const Eigen::Vector2d& n,
      double d);

  std::pair<OccPolygon, OccPolygon>
  SplitPolygon(
      const OccPolygon& poly,
      const Eigen::Vector2d& axis,
      double split);

  bool StopCriterion(
      const OccPolygon& poly,
      const OBB& box,
      int depth);

  void CollectLeafBoxes(
      Node* const node, 
      std::vector<OBB>* const boxes,
      const OccPolygon* const original_polygon = nullptr);

  void CollectLeafBoxes(
      const pnc::EmOccObstacle& occ_obstacle,
      Node* const node, 
      std::vector<OBB>* const boxes,
      const OccPolygon* const original_polygon = nullptr);
  
  bool CanMergeOBB(
      const OBB& a, const OBB& b);

  OBB MergeOBB(
      const OBB& a, const OBB& b);

  OBB SmoothOBB(
      const OBB& prev, const OBB& curr, const double alpha);

 private:
  pnc::OccConfig config_;

  // box 的自增 ID 分配器。
  int next_box_id_ = 0;

  // 上一帧的跟踪缓存，用于简单数据关联和平滑。
  std::unordered_map<int, OBB> obb_tracks_;

  pnc::LocalizePose last_localize_pose_;

  bool is_leadvehicle_ = false;
};

} // namespace occ
} // namespace pnc
} // namespace deepway
