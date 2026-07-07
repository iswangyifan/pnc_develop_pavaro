/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/occ/polygon_decomposer.h"

#include "common/occ/util.h"
#include "common/file/file.h"

namespace deepway {
namespace pnc {
namespace occ {

bool PolygonDecomposer::Init(
    const std::string& config_file) {
  bool status = pnc::File::GetProtoConfig<pnc::OccConfig>(
      config_file, &config_);
  AINFO << "Occ Polygon Decomposer Config:";
  AINFO << config_.DebugString();
  if (!status) {
    AERROR << "Occ Polygon Decomposer File load failed!";
    return false;
  } 
  return true;
}

void PolygonDecomposer::Init(
    const pnc::OccConfig& config) {
  config_ = config;
}

void PolygonDecomposer::Process(
    const pnc::OccpncDetection& occ_input,
    std::vector<OBB>* const boxes_out) {
  next_box_id_ = 0;
  boxes_out->clear();
  std::vector<OccPolygon> polygons;
  TransformToEgoLoc(occ_input, &polygons);
  for (const auto& poly : polygons) {
    auto tree = BuildTree(poly);
    CollectLeafBoxes(tree.get(), boxes_out, &poly);
  }
}

void PolygonDecomposer::Process(
    const pnc::EmOccObstacles& occ_input,
    std::vector<OBB>* const boxes_out) {
  next_box_id_ = 0;
  boxes_out->clear();
  std::vector<OccPolygon> polygons;
  TransformToEgoLoc(occ_input, &polygons);

  int num = static_cast<int>(polygons.size());
  for (int i = 0; i < num; ++i) {
    const auto& occ_obstacle = occ_input.occ_obstacles(i);
    is_leadvehicle_ = occ_obstacle.platoon_veh_order() == 0;
    ADEBUG << "polygon id: " << occ_obstacle.id()
           << ", " << is_leadvehicle_
           << ", type: " << occ_obstacle.type()
           << ", sub type: " << occ_obstacle.sub_type();
    const auto& poly = polygons[i];
    auto tree = BuildTree(poly);
    CollectLeafBoxes(occ_obstacle, tree.get(), boxes_out, &poly);
  }
}

void PolygonDecomposer::TransformToEgoLoc(
    const pnc::OccpncDetection& occ_input,
    std::vector<OccPolygon>* const polygons) {
  pnc::LocalizePose from = pnc::TruckStateProvider::localize_pose();
  pnc::LocalizePose to = pnc::TruckStateProvider::localize_pose();
  if (occ_input.has_localization_pose()) {
    from.x = occ_input.localization_pose().x();
    from.y = occ_input.localization_pose().y();
    from.heading = occ_input.localization_pose().theta();
  }

  for (const auto& occ_polygon : occ_input.polygons()) {
    if (occ_polygon.points_size() < 3) {
      continue;
    }
    OccPolygon polygon;
    for (const auto& pt : occ_polygon.points()) {
      double x = pt.x();
      double y = pt.y();
      pnc::PathPointPropagate(from, to, &x, &y);
      polygon.outer().push_back(OccPoint(x, y));
    }
    polygons->push_back(polygon);
  }
  
}

void PolygonDecomposer::TransformToEgoLoc(
    const pnc::EmOccObstacles& occ_input,
    std::vector<OccPolygon>* const polygons) {
  pnc::LocalizePose from = pnc::TruckStateProvider::localize_pose();
  pnc::LocalizePose to = pnc::TruckStateProvider::localize_pose();
  if (occ_input.has_localization_pose()) {
    from.x = occ_input.localization_pose().x();
    from.y = occ_input.localization_pose().y();
    from.heading = occ_input.localization_pose().theta();
  }

  for (const auto& occ_obstacle : occ_input.occ_obstacles()) {
    if (occ_obstacle.points_size() < 3) {
      continue;
    }

    OccPolygon polygon;
    for (const auto& pt : occ_obstacle.points()) {
      double x = pt.x();
      double y = pt.y();
      pnc::PathPointPropagate(from, to, &x, &y);
      polygon.outer().push_back(OccPoint(x, y));
    }
    bg::correct(polygon);
    polygons->push_back(polygon);
  }
}

std::unique_ptr<PolygonDecomposer::Node> 
PolygonDecomposer::BuildTree(const OccPolygon& poly, int depth) {
  auto node = std::make_unique<Node>();
  node->poly = poly;
  node->box = HybridFitOBB(poly);
  if (is_leadvehicle_) {
    return node;
  }

  if (StopCriterion(poly, node->box, depth)) {
    return node;
  }

  // ---------------- longest axis ----------------
  Eigen::Vector2d axis = node->box.half_u > node->box.half_v ? node->box.axis_u : node->box.axis_v;
  double min_proj = 1e18;
  double max_proj = -1e18;

  for (auto& p : poly.outer()) {
    double v = ToEigen(p).dot(axis);
    min_proj = std::fmin(min_proj, v);
    max_proj = std::fmax(max_proj, v);
  }
  double s = 0.5 * (min_proj + max_proj); // 中点切分
  
  auto res = SplitPolygon(poly, axis, s);
  if (res.first.outer().size() < 4 || res.second.outer().size() < 4) {
    return node;
  }
    
  OBB b1 = HybridFitOBB(res.first);
  OBB b2 = HybridFitOBB(res.second);
  double cost = b1.area + b2.area;
  double gain = node->box.area - cost;
  double relative_gain = gain / node->box.area;

  if (relative_gain < config_.relative_split_gain()) {
    return node;
  }

  node->leaf = false;
  node->left = BuildTree(res.first, depth + 1);
  node->right = BuildTree(res.second, depth + 1);

  return node;
}

OBB PolygonDecomposer::FitOBB(const OccPolygon& poly) {
  std::vector<Eigen::Vector2d> pts;
  for (auto& p : poly.outer()) {
    pts.emplace_back(p.x(), p.y());
  }

  int N = static_cast<int>(pts.size());
  Eigen::Vector2d mean(0, 0);
  for (auto& p : pts) {
    mean += p;
  }
  mean /= N;

  Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
  for (auto& p : pts) {
    Eigen::Vector2d d = p - mean;
    cov += d * d.transpose();
  }
  cov /= N;

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(cov);
  Eigen::Vector2d u = solver.eigenvectors().col(1).normalized();
  Eigen::Vector2d v(-u.y(), u.x());
  double heading = std::atan2(u.y(), u.x());

  double min_u = 1e18;
  double max_u = -1e18;
  double min_v = 1e18;
  double max_v = -1e18;

  for (auto& p : pts) {
    double pu = p.dot(u);
    double pv = p.dot(v);

    min_u = std::fmin(min_u, pu);
    max_u = std::fmax(max_u, pu);
    min_v = std::fmin(min_v, pv);
    max_v = std::fmax(max_v, pv);
  }

  OBB box;
  box.axis_u = u;
  box.axis_v = v;
  box.half_u = 0.5 * (max_u - min_u);
  box.half_v = 0.5 * (max_v - min_v);
  box.center = ((max_u + min_u) * 0.5) * u +
               ((max_v + min_v) * 0.5) * v;
  box.heading = heading;
  box.area = 4.0 * box.half_u * box.half_v;

  Eigen::Vector2d c = box.center;
  Eigen::Vector2d p1 = c + box.half_u * u + box.half_v * v;
  Eigen::Vector2d p2 = c - box.half_u * u + box.half_v * v;
  Eigen::Vector2d p3 = c - box.half_u * u - box.half_v * v;
  Eigen::Vector2d p4 = c + box.half_u * u - box.half_v * v;

  box.polygon.outer().push_back(ToOccPoint(p1));
  box.polygon.outer().push_back(ToOccPoint(p2));
  box.polygon.outer().push_back(ToOccPoint(p3));
  box.polygon.outer().push_back(ToOccPoint(p4));
  box.polygon.outer().push_back(ToOccPoint(p1));

  return box;
}

OBB PolygonDecomposer::HybridFitOBB(const OccPolygon& poly) {
  const auto& pts = poly.outer();
  size_t N = pts.size()-1;

  double heading = ComputeHybridHeading(poly);

  // // 构建旋转矩阵
  Eigen::Vector2d u(std::cos(heading), std::sin(heading));
  Eigen::Vector2d v(-u.y(), u.x());
  double min_u = 1e18, max_u = -1e18;
  double min_v = 1e18, max_v = -1e18;

  for (size_t i = 0; i < N; i++) {
    Eigen::Vector2d p(bg::get<0>(pts[i]), bg::get<1>(pts[i]));
    double proj_u = p.dot(u);
    double proj_v = p.dot(v);

    min_u = std::min(min_u, proj_u);
    max_u = std::max(max_u, proj_u);
    min_v = std::min(min_v, proj_v);
    max_v = std::max(max_v, proj_v);
  }

  OBB box;
  box.half_u = 0.5 * (max_u - min_u);
  box.half_v = 0.5 * (max_v - min_v);
  box.center = 0.5 * (min_u + max_u) * u + 0.5 * (min_v + max_v) * v;
  box.axis_u = u;
  box.axis_v = v;
  box.heading = heading;
  box.area = (2.0 * box.half_u) * (2.0 * box.half_v);

  // 生成四角 polygon
  box.polygon.outer().resize(5);
  Eigen::Vector2d corners[4] = {
    box.center +  box.half_u * u +  box.half_v * v,
    box.center -  box.half_u * u +  box.half_v * v,
    box.center -  box.half_u * u -  box.half_v * v,
    box.center +  box.half_u * u -  box.half_v * v
  };

  for (int i = 0; i < 4; i++) {
    bg::set<0>(box.polygon.outer()[i], corners[i].x());
    bg::set<1>(box.polygon.outer()[i], corners[i].y());
  }
  box.polygon.outer()[4] = box.polygon.outer()[0]; // 闭合
  bg::correct(box.polygon);

  return box;
}

double PolygonDecomposer::ComputeHybridHeading(
    const OccPolygon& poly) {
  double pca_heading = ComputePCAHeading(poly);
  double edge_heading = ComputeLongestEdgeHeading(poly);
  if (is_leadvehicle_) {
    return edge_heading;
  }
  
  if (config_.parallel_ego()) {
    return 0.0;
  }

  double diff = edge_heading - pca_heading;
  while (diff > M_PI) {
    diff -= 2.0 * M_PI;
  }
  while (diff < -M_PI) {
    diff += 2.0 * M_PI;
  }

  const double threshold = 0.0 * M_PI / 180.0; // 10度
  if(std::fabs(diff) > threshold) {
    return edge_heading;
  } 
  return pca_heading;
}

// PCA Heading
double PolygonDecomposer::ComputePCAHeading(
    const OccPolygon& poly) {
  const auto& pts = poly.outer();
  size_t N = pts.size() - 1;

  Eigen::MatrixXd data(2, N);
  for(size_t i = 0; i < N; i++) {
    data(0,i) = bg::get<0>(pts[i]);
    data(1,i) = bg::get<1>(pts[i]);
  }

  Eigen::Vector2d mean = data.rowwise().mean();
  Eigen::MatrixXd centered = data.colwise() - mean;
  Eigen::Matrix2d cov = centered * centered.transpose() / double(N);

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(cov);
  Eigen::Vector2d major_axis = solver.eigenvectors().col(1).normalized();

  double heading = std::atan2(major_axis.y(), major_axis.x());
  return heading;
}

// Longest Edge Heading
double PolygonDecomposer::ComputeLongestEdgeHeading(
    const OccPolygon& poly) {
  const auto& pts = poly.outer();
  size_t N = pts.size()-1;

  double max_len = -1.0;
  double heading = 0.0;

  for(size_t i = 0; i < N; i++) {
    double dx = bg::get<0>(pts[i + 1]) - bg::get<0>(pts[i]);
    double dy = bg::get<1>(pts[i + 1]) - bg::get<1>(pts[i]);
    double len = std::hypot(dx, dy);
    if(len > max_len) {
      max_len = len;
      heading = std::atan2(dy, dx);
    }
  }
  return heading;
}

OccPolygon PolygonDecomposer::ClipPolygon(
    const OccPolygon& poly,
    const Eigen::Vector2d& n,
    double d) {
  OccPolygon out;
  auto& pts = poly.outer();
  int N = static_cast<int>(pts.size());

  for (int i = 0; i < N - 1; i++) {
    Eigen::Vector2d A = ToEigen(pts[i]);
    Eigen::Vector2d B = ToEigen(pts[i + 1]);

    bool inA = Inside(A, n, d);
    bool inB = Inside(B, n, d);

    if (inA && inB) {
      out.outer().push_back(pts[i + 1]);
    } else if (inA && !inB) {
      auto I = Intersect(A, B, n, d);
      out.outer().push_back(ToOccPoint(I));
    } else if (!inA && inB) {
      auto I = Intersect(A,B,n,d);
      out.outer().push_back(ToOccPoint(I));
      out.outer().push_back(pts[i + 1]);
    }
  }

  if (!out.outer().empty()) {
    out.outer().push_back(out.outer().front());
  }
  bg::correct(out); 
  return out;
}

std::pair<OccPolygon, OccPolygon>
PolygonDecomposer::SplitPolygon(
    const OccPolygon& poly,
    const Eigen::Vector2d& axis,
    double split) {
  OccPolygon left = ClipPolygon(poly, axis, split);
  OccPolygon right = ClipPolygon(poly, -axis, -split);
  return {left, right};
}

bool PolygonDecomposer::StopCriterion(
    const OccPolygon& poly,
    const OBB& box,
    int depth) {
  double precision = std::fabs(bg::area(poly)) / box.area;
  // if (depth == 0) {
  //   AERROR << "precision: " << precision
  //          << ", polygon area: " << bg::area(poly)
  //          << ", obb area: " << box.area;
  // }
  if (precision > config_.obb_precision()) {
    return true;
  }
  
  if (depth >= config_.recursive_depth()) {
    return true;
  }
        
  if (box.half_u < config_.min_size() / 2.0 + 1e-5) {
    return true;
  }
        
  if (box.half_v < config_.min_size() / 2.0 + 1e-5) {
    return true;
  }
  
  return false;
}

void PolygonDecomposer::CollectLeafBoxes(
    PolygonDecomposer::Node* const node,
    std::vector<OBB>* const boxes,
    const OccPolygon* const original_polygon) {
  if (!node) {
    return;
  }  

  if (node->leaf) {
    node->box.id = next_box_id_;
    next_box_id_++;
    if (original_polygon != nullptr) {
      node->box.original_polygon = *original_polygon;
    }
    boxes->push_back(node->box);
    return;
  }

  CollectLeafBoxes(node->left.get(), boxes, original_polygon);
  CollectLeafBoxes(node->right.get(), boxes, original_polygon);
}

void PolygonDecomposer::CollectLeafBoxes(
    const pnc::EmOccObstacle& occ_obstacle,
    PolygonDecomposer::Node* const node,
    std::vector<OBB>* const boxes,
    const OccPolygon* const original_polygon) {
  if (!node) {
    return;
  }  

  if (node->leaf) {
    node->box.id = next_box_id_;
    next_box_id_++;

    node->box.occ_obstacle_id = occ_obstacle.id();
    node->box.velocity = occ_obstacle.velocity();
    node->box.acceleration = occ_obstacle.acceleration();
    node->box.type = occ_obstacle.type();
    node->box.sub_type = occ_obstacle.sub_type();
    
    node->box.lane_ids.clear();
    for (const auto& lane_id : occ_obstacle.lane_ids()) {
      node->box.lane_ids.push_back(lane_id);
    }

    node->box.fusion_state = occ_obstacle.fusion_state();
    node->box.platoon_veh_order = occ_obstacle.platoon_veh_order();

    if (original_polygon != nullptr) {
      node->box.original_polygon = *original_polygon;
    }

    boxes->push_back(node->box);
    return;
  }

  CollectLeafBoxes(occ_obstacle, node->left.get(), boxes, original_polygon);
  CollectLeafBoxes(occ_obstacle, node->right.get(), boxes, original_polygon);
}

bool PolygonDecomposer::CanMergeOBB(
    const OBB& a, const OBB& b) {
  double angle = AngleDiff(a.axis_u, b.axis_u);
  if (angle > config_.merge_obb_angle_diff() * M_PI / 180.0) {
    return false;
  }
  
  double dist = (a.center - b.center).norm();
  if (dist > config_.merge_obb_center_dis()) {
    return false;
  }
  return true;
}

OBB PolygonDecomposer::MergeOBB(
    const OBB& a, const OBB& b) {
  OccPolygon poly;
  for (auto& p : a.polygon.outer()) {
    poly.outer().push_back(p);
  }
  
  for (auto& p : b.polygon.outer()) {
    poly.outer().push_back(p);
  }
  
  OccPolygon hull;
  bg::convex_hull(poly, hull);
  return FitOBB(hull);
}

OBB PolygonDecomposer::SmoothOBB(
    const OBB& prev, const OBB& curr, const double alpha) {
  OBB out = curr;
  out.center = alpha * curr.center + (1.0 - alpha) * prev.center;
  out.half_u = alpha * curr.half_u + (1.0 - alpha) * prev.half_u;
  out.half_v = alpha * curr.half_v + (1.0 - alpha) * prev.half_v;

  Eigen::Vector2d u = alpha * curr.axis_u + (1.0 - alpha) * prev.axis_u;
  u.normalize();
  out.axis_u = u;
  out.axis_v = Eigen::Vector2d(-u.y(), u.x());
  return out;
}

} // namespace occ
} // namespace pnc
} // namespace deepway
