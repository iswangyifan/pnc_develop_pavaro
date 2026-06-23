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
    CollectLeafBoxes(tree.get(), boxes_out);
  }
}

void PolygonDecomposer::TransformToEgoLoc(
    const pnc::OccpncDetection& occ_input,
    std::vector<OccPolygon>* const polygons) {
  pnc::LocalizePose from = pnc::TruckStateProvider::localize_pose();
  pnc::LocalizePose to = pnc::TruckStateProvider::localize_pose();
  // if (occ_input.has_localization_pose()) {
  //   from.x = occ_input.localization_pose().x();
  //   from.y = occ_input.localization_pose().y();
  //   from.heading = occ_input.localization_pose().theta();
  // }

  for (const auto& occ_polygon : occ_input.occ_obstacles()) {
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

std::unique_ptr<PolygonDecomposer::Node> 
PolygonDecomposer::BuildTree(const OccPolygon& poly, int depth) {
  auto node = std::make_unique<Node>();
  node->poly = poly;
  node->box = FitOBB(poly);
  if (StopCriterion(poly, node->box, depth)) {
    return node;
  }

  Eigen::Vector2d axis = node->box.axis_u;
  double best_cost = std::numeric_limits<double>::max();

  OccPolygon best_left;
  OccPolygon best_right;

  double min_proj = 1e18;
  double max_proj = -1e18;

  for (auto& p : poly.outer()) {
    double v = ToEigen(p).dot(axis);
    min_proj = std::fmin(min_proj, v);
    max_proj = std::fmax(max_proj, v);
  }
  
  int split_sample = static_cast<int>(config_.split_sample());
  for (int i = 1; i <= split_sample; i++) {
    double t = i / (split_sample + 1.0);
    double s = min_proj * (1 - t) + max_proj * t;
    auto res = SplitPolygon(poly, axis, s);
    if (res.first.outer().size() < 4) {
      continue;
    }
    
    if (res.second.outer().size() < 4) {
      continue;
    }

    OBB b1 = FitOBB(res.first);
    OBB b2 = FitOBB(res.second);
    double cost = b1.area + b2.area;
    if (cost < best_cost) {
      best_cost = cost;
      best_left = res.first;
      best_right = res.second;
    }
  }

  double gain = node->box.area - best_cost;
  double relative_gain = gain / node->box.area;
  if (relative_gain < config_.relative_split_gain()) {
    return node;
  }

  node->leaf = false;
  node->left = BuildTree(best_left, depth + 1);
  node->right = BuildTree(best_right, depth + 1);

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
  double precision = bg::area(poly) / box.area;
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
    PolygonDecomposer::Node* node,
    std::vector<OBB>* const boxes) {
  if (!node) {
    return;
  }  

  if (node->leaf) {
    node->box.id = next_box_id_;
    next_box_id_++;
    boxes->push_back(node->box);
    return;
  }

  CollectLeafBoxes(node->left.get(), boxes);
  CollectLeafBoxes(node->right.get(), boxes);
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
