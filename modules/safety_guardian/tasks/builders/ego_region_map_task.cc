/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/builders/ego_region_map_task.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/geometry/geometry2d.h"
#include "common/types/ego_state.h"
#include "common/world/ego_region_map.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = geometry;

constexpr double kEpsilon = 1.0e-6;
constexpr double kKphToMps = 1.0 / 3.6;

struct VehicleBodyPose {
  geom::Point2D reference;
  double heading = 0.0;
  double front_offset_m = 0.0;
  double rear_offset_m = 0.0;
  double half_width_m = 0.0;
};

geom::Point2D OffsetPoint(const geom::Point2D& origin, double heading,
                          double longitudinal, double lateral) {
  const double cos_h = std::cos(heading);
  const double sin_h = std::sin(heading);
  return {origin.x + longitudinal * cos_h - lateral * sin_h,
          origin.y + longitudinal * sin_h + lateral * cos_h};
}

geom::Polygon2D BuildLateralStrip(const VehicleBodyPose& body,
                                  double lon_extend_m, double inner_lateral_m,
                                  double outer_lateral_m) {
  const double front = std::max(0.0, body.front_offset_m) + lon_extend_m;
  const double rear = std::max(0.0, body.rear_offset_m) + lon_extend_m;
  geom::Polygon2D polygon;
  polygon.reserve(4);
  polygon.push_back(
      OffsetPoint(body.reference, body.heading, front, outer_lateral_m));
  polygon.push_back(
      OffsetPoint(body.reference, body.heading, front, inner_lateral_m));
  polygon.push_back(
      OffsetPoint(body.reference, body.heading, -rear, inner_lateral_m));
  polygon.push_back(
      OffsetPoint(body.reference, body.heading, -rear, outer_lateral_m));
  return polygon;
}

geom::Polygon2D MergePolygons(std::vector<geom::Point2D> points) {
  return geom::ConvexHull(std::move(points));
}

geom::Polygon2D MergeTwoPolygons(const geom::Polygon2D& lhs,
                                 const geom::Polygon2D& rhs) {
  std::vector<geom::Point2D> points;
  points.reserve(lhs.size() + rhs.size());
  points.insert(points.end(), lhs.begin(), lhs.end());
  points.insert(points.end(), rhs.begin(), rhs.end());
  return MergePolygons(std::move(points));
}

geom::Polygon2D BuildForwardSector(const geom::Point2D& center, double heading,
                                   double radius_m, double half_angle_rad,
                                   int arc_samples) {
  const int samples = std::max(4, arc_samples);
  const double radius = std::max(0.0, radius_m);
  const double half_angle =
      std::min(M_PI_2, std::max(kEpsilon, half_angle_rad));
  geom::Polygon2D polygon;
  polygon.reserve(static_cast<std::size_t>(samples) + 2U);
  // Apex at the bumper, then the forward arc from +half_angle to -half_angle.
  polygon.push_back(center);
  for (int i = 0; i <= samples; ++i) {
    const double ratio =
        static_cast<double>(i) / static_cast<double>(samples);
    const double local_angle = half_angle - ratio * (2.0 * half_angle);
    const double lon = radius * std::cos(local_angle);
    const double lat = radius * std::sin(local_angle);
    polygon.push_back(OffsetPoint(center, heading, lon, lat));
  }
  return polygon;
}

template <typename PointT>
geom::Polygon2D BuildPathCorridor(const std::vector<PointT>& points,
                                  double half_width_m, double max_s_m,
                                  double stop_speed_mps, bool stop_on_low_speed) {
  if (points.size() < 2U || half_width_m <= kEpsilon) {
    return {};
  }

  std::vector<geom::Point2D> left;
  std::vector<geom::Point2D> right;
  left.reserve(points.size());
  right.reserve(points.size());

  const double max_s = std::max(0.0, max_s_m);
  const double half_width = std::max(0.0, half_width_m);
  bool saw_motion = false;

  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto& point = points[i];
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.theta)) {
      continue;
    }
    if (point.s > max_s + kEpsilon) {
      break;
    }
    if (stop_on_low_speed) {
      if (point.v > stop_speed_mps) {
        saw_motion = true;
      } else if (saw_motion || i > 0U) {
        // Planning has already decelerated to a stop: do not extend further.
        break;
      }
    }

    double heading = point.theta;
    if (i + 1U < points.size()) {
      geom::Point2D direction;
      const geom::Point2D start{point.x, point.y};
      const geom::Point2D end{points[i + 1U].x, points[i + 1U].y};
      if (geom::BuildDirectionBetweenPoints(start, end, &direction)) {
        heading = std::atan2(direction.y, direction.x);
      }
    } else if (i > 0U) {
      geom::Point2D direction;
      const geom::Point2D start{points[i - 1U].x, points[i - 1U].y};
      const geom::Point2D end{point.x, point.y};
      if (geom::BuildDirectionBetweenPoints(start, end, &direction)) {
        heading = std::atan2(direction.y, direction.x);
      }
    }

    const geom::Point2D origin{point.x, point.y};
    left.push_back(OffsetPoint(origin, heading, 0.0, half_width));
    right.push_back(OffsetPoint(origin, heading, 0.0, -half_width));
  }

  if (left.size() < 2U || right.size() < 2U) {
    return {};
  }

  geom::Polygon2D polygon;
  polygon.reserve(left.size() + right.size());
  polygon.insert(polygon.end(), left.begin(), left.end());
  polygon.insert(polygon.end(), right.rbegin(), right.rend());
  return polygon;
}

geom::Polygon2D BuildSpreadingHalfCrossing(const geom::Point2D& bumper,
                                           double heading, double length_m,
                                           double base_half_width_m,
                                           double far_half_width_m,
                                           bool left_side) {
  const double length = std::max(0.0, length_m);
  const double base_w = std::max(0.0, base_half_width_m);
  const double far_w = std::max(base_w, far_half_width_m);
  const double sign = left_side ? 1.0 : -1.0;

  geom::Polygon2D polygon;
  polygon.reserve(4);
  // Base on bumper: centerline -> outer; far edge opens outward.
  polygon.push_back(OffsetPoint(bumper, heading, 0.0, 0.0));
  polygon.push_back(OffsetPoint(bumper, heading, 0.0, sign * base_w));
  polygon.push_back(OffsetPoint(bumper, heading, length, sign * far_w));
  polygon.push_back(OffsetPoint(bumper, heading, length, 0.0));
  return polygon;
}

geom::Polygon2D BuildSideCutIn(const geom::Point2D& bumper, double heading,
                               double length_m, double inner_lateral_m,
                               double outer_lateral_m, bool left_side) {
  const double length = std::max(0.0, length_m);
  const double inner = std::max(0.0, inner_lateral_m);
  const double outer = std::max(inner, outer_lateral_m);
  const double sign = left_side ? 1.0 : -1.0;
  geom::Polygon2D polygon;
  polygon.reserve(4);
  polygon.push_back(OffsetPoint(bumper, heading, 0.0, sign * inner));
  polygon.push_back(OffsetPoint(bumper, heading, 0.0, sign * outer));
  polygon.push_back(OffsetPoint(bumper, heading, length, sign * outer));
  polygon.push_back(OffsetPoint(bumper, heading, length, sign * inner));
  return polygon;
}

double ClampLaneWidth(double lane_width_m, const EgoRegionMapConfig& config) {
  const double width = lane_width_m > kEpsilon ? lane_width_m
                                               : config.default_lane_width_m;
  return std::min(std::max(0.1, width), config.max_lane_width_m);
}

// History is stored in world / UTM. Region polygons overlap obstacles in loc.
// Convert each history point into the current loc frame before paving the rear
// corridor.
std::vector<WorldModelHistoryPoint> HistoryPointsToLocFrame(
    const std::vector<WorldModelHistoryPoint>& world_points,
    const EgoState& ego) {
  std::vector<WorldModelHistoryPoint> loc_points;
  if (!geom::IsFinite(ego.world_x) || !geom::IsFinite(ego.world_y) ||
      !geom::IsFinite(ego.world_heading) || !geom::IsFinite(ego.loc_x) ||
      !geom::IsFinite(ego.loc_y) || !geom::IsFinite(ego.loc_heading)) {
    return loc_points;
  }

  const double cos_w = std::cos(ego.world_heading);
  const double sin_w = std::sin(ego.world_heading);
  const double cos_l = std::cos(ego.loc_heading);
  const double sin_l = std::sin(ego.loc_heading);
  loc_points.reserve(world_points.size());
  for (const auto& world_point : world_points) {
    if (!std::isfinite(world_point.x) || !std::isfinite(world_point.y) ||
        !std::isfinite(world_point.theta)) {
      continue;
    }
    const double dx = world_point.x - ego.world_x;
    const double dy = world_point.y - ego.world_y;
    const double veh_x = dx * cos_w + dy * sin_w;
    const double veh_y = -dx * sin_w + dy * cos_w;
    WorldModelHistoryPoint loc_point = world_point;
    loc_point.x = ego.loc_x + veh_x * cos_l - veh_y * sin_l;
    loc_point.y = ego.loc_y + veh_x * sin_l + veh_y * cos_l;
    loc_point.theta =
        geom::NormalizeAngle(world_point.theta - ego.world_heading +
                             ego.loc_heading);
    loc_points.push_back(loc_point);
  }
  return loc_points;
}

bool ParseFollowVehicleId(const std::string& text, int32_t* id) {
  if (id == nullptr || text.empty() || text == "-1") {
    return false;
  }
  char* end = nullptr;
  const long parsed = std::strtol(text.c_str(), &end, 10);
  if (end == text.c_str() || end == nullptr || *end != '\0') {
    return false;
  }
  *id = static_cast<int32_t>(parsed);
  return true;
}

double LongitudinalS(const geom::Point2D& point, const EgoState& ego) {
  const double dx = point.x - ego.loc_x;
  const double dy = point.y - ego.loc_y;
  return dx * std::cos(ego.loc_heading) + dy * std::sin(ego.loc_heading);
}

const pnc::LeadVehicle* SelectLeadVehicleForCutIn(
    const InputSnapshot& input) {
  if (!input.lead_vehicles.received ||
      input.lead_vehicles_snapshot.lead_vehicles_size() == 0) {
    return nullptr;
  }

  const auto& lead_vehicles = input.lead_vehicles_snapshot.lead_vehicles();
  const auto& planning = input.planning_snapshot;
  if (!planning.follow_vehicle_id.empty() &&
      planning.follow_vehicle_id != "-1") {
    for (const auto& vehicle : lead_vehicles) {
      if (std::to_string(vehicle.id()) == planning.follow_vehicle_id) {
        return &vehicle;
      }
    }
    int32_t follow_id = 0;
    if (ParseFollowVehicleId(planning.follow_vehicle_id, &follow_id)) {
      for (const auto& vehicle : lead_vehicles) {
        if (vehicle.id() == follow_id) {
          return &vehicle;
        }
      }
    }
  }

  if (lead_vehicles.size() == 1) {
    return &lead_vehicles.Get(0);
  }

  const pnc::LeadVehicle* best = nullptr;
  double best_score = std::numeric_limits<double>::infinity();
  for (const auto& vehicle : lead_vehicles) {
    if (!vehicle.has_position() || !geom::IsFinite(vehicle.position().x()) ||
        !geom::IsFinite(vehicle.position().y())) {
      continue;
    }
    const double x = vehicle.position().x();
    const double y = vehicle.position().y();
    if (x <= 0.0) {
      continue;
    }
    const double score = x * x + y * y;
    if (score < best_score) {
      best_score = score;
      best = &vehicle;
    }
  }
  return best;
}

// Distance from ego bumper to the rear-most point of the lead box along ego
// heading. Lead pose is the loc-frame EM position used by debug overlay.
bool LeadRearDistanceFromBumper(const InputSnapshot& input, const EgoState& ego,
                                double ego_front_offset_m, double margin_m,
                                double* distance_m) {
  if (distance_m == nullptr) {
    return false;
  }
  const pnc::LeadVehicle* lead = SelectLeadVehicleForCutIn(input);
  if (lead == nullptr || !lead->has_position() ||
      !geom::IsFinite(lead->position().x()) ||
      !geom::IsFinite(lead->position().y())) {
    return false;
  }

  const geom::Point2D center{lead->position().x(), lead->position().y()};
  double min_s = LongitudinalS(center, ego);
  const double heading =
      lead->position().has_theta() && geom::IsFinite(lead->position().theta())
          ? lead->position().theta()
          : ego.loc_heading;
  if (lead->has_length() && lead->length() > kEpsilon) {
    const double half_length = 0.5 * lead->length();
    const double half_width =
        lead->has_width() && lead->width() > kEpsilon ? 0.5 * lead->width()
                                                      : 0.0;
    const auto box =
        geom::BuildOrientedBox(center, heading, half_length, half_width);
    for (const auto& point : box) {
      min_s = std::min(min_s, LongitudinalS(point, ego));
    }
  }

  *distance_m = min_s - std::max(0.0, ego_front_offset_m) -
                std::max(0.0, margin_m);
  return true;
}

bool ResolveTrailerBody(const Frame& frame, const EgoRegionMapConfig& config,
                        const TrailerCollisionConfig& trailer_config,
                        const EgoState& ego, VehicleBodyPose* trailer_body,
                        double* articulation_rad) {
  if (trailer_body == nullptr || articulation_rad == nullptr) {
    return false;
  }
  if (!trailer_config.enabled) {
    return false;
  }
  const auto& input = frame.input_snapshot();
  const auto& trailer = input.trailer_detection_snapshot;
  const auto& topic = input.trailer_detection;
  if (!trailer.valid() || !topic.received || !geom::IsFinite(trailer.theta())) {
    return false;
  }
  if (frame.timestamp_sec() - topic.last_receive_time_sec >
      config.trailer_freshness_sec) {
    return false;
  }

  const double cos_h = std::cos(ego.loc_heading);
  const double sin_h = std::sin(ego.loc_heading);
  const geom::Point2D hitch{
      ego.loc_x - trailer_config.tractor_rear_axle_to_hitch_m * cos_h,
      ego.loc_y - trailer_config.tractor_rear_axle_to_hitch_m * sin_h};
  *articulation_rad = trailer.theta();
  const double trailer_heading =
      geom::NormalizeAngle(ego.loc_heading + trailer.theta());
  trailer_body->reference = {
      hitch.x - trailer_config.hitch_to_trailer_axle_m *
                    std::cos(trailer_heading),
      hitch.y - trailer_config.hitch_to_trailer_axle_m *
                    std::sin(trailer_heading)};
  trailer_body->heading = trailer_heading;
  trailer_body->front_offset_m = trailer_config.trailer_front_offset_m;
  trailer_body->rear_offset_m = trailer_config.trailer_rear_offset_m;
  trailer_body->half_width_m = trailer_config.trailer_half_width_m;
  return true;
}

}  // namespace

EgoRegionMapTask::EgoRegionMapTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "EgoRegionMapTask";
}

bool EgoRegionMapTask::Init() { return true; }

void EgoRegionMapTask::Reset() {}

bool EgoRegionMapTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr) {
    return false;
  }

  auto* world_model = frame->mutable_world_model();
  world_model->ego_region_map = EgoRegionMap{};
  world_model->has_ego_region_map = false;

  const auto& config = injector_->internal()->config().ego_region_map;
  if (!config.enabled) {
    world_model->ego_region_map.invalid_reason = "disabled";
    return true;
  }

  if (!frame->ego_model().HasState() || !frame->ego_model().State().valid) {
    world_model->ego_region_map.invalid_reason = "ego_state_invalid";
    return true;
  }
  const EgoState& ego = frame->ego_model().State();

  const auto& trailer_config = injector_->internal()->config().trailer_collision;
  EgoRegionMap* regions = &world_model->ego_region_map;

  VehicleBodyPose tractor;
  tractor.reference = {ego.loc_x, ego.loc_y};
  tractor.heading = ego.loc_heading;
  tractor.front_offset_m = config.ego_front_offset_m;
  tractor.rear_offset_m = config.ego_rear_offset_m;
  tractor.half_width_m = config.ego_half_width_m;

  regions->tractor_polygon = geom::BuildVehicleBoxFromReference(
      tractor.reference, tractor.heading, tractor.front_offset_m,
      tractor.rear_offset_m, tractor.half_width_m);

  VehicleBodyPose trailer;
  double articulation_rad = 0.0;
  regions->has_trailer = ResolveTrailerBody(
      *frame, config, trailer_config, ego, &trailer, &articulation_rad);
  if (regions->has_trailer) {
    regions->trailer_polygon = geom::BuildVehicleBoxFromReference(
        trailer.reference, trailer.heading, trailer.front_offset_m,
        trailer.rear_offset_m, trailer.half_width_m);
    regions->articulation_angle_rad = articulation_rad;
    regions->articulation_angle_valid = true;
  }

  const geom::Point2D bumper =
      OffsetPoint(tractor.reference, tractor.heading, tractor.front_offset_m,
                  0.0);
  const double ego_speed = std::max(0.0, frame->ego_model().SpeedMpsOr(0.0));
  const double lane_width =
      ClampLaneWidth(config.default_lane_width_m, config);
  const double half_w = tractor.half_width_m;
  const bool use_dual_body =
      regions->has_trailer && regions->articulation_angle_valid &&
      std::fabs(articulation_rad) * 180.0 / M_PI >=
          config.large_articulation_angle_deg;

  // 2) Front blind sector at bumper.
  const double front_blind_half_angle_rad =
      config.front_blind_half_angle_deg * M_PI / 180.0;
  regions->front_blind_area = BuildForwardSector(
      bumper, tractor.heading, config.front_blind_radius_m,
      front_blind_half_angle_rad, config.front_blind_arc_samples);

  // 3) Front driving along planning path (stop early if trajectory stops).
  const double driving_half_width =
      half_w + std::max(0.0, config.front_driving_lateral_offset_m);
  const auto& predicted_trajectory =
      frame->ego_model().PredictedTrajectory();
  if (predicted_trajectory.HasTimeTrajectory()) {
    const auto trajectory = predicted_trajectory.SamplesAsTrajectory();
    regions->front_driving_area = BuildPathCorridor(
        trajectory, driving_half_width,
        config.front_driving_max_s_m, config.front_driving_stop_speed_mps,
        true);
  } else if (predicted_trajectory.HasPathGeometry()) {
    const auto path = predicted_trajectory.PathPointsAsTrajectory();
    regions->front_driving_area = BuildPathCorridor(
        path, driving_half_width, config.front_driving_max_s_m, 0.0, false);
  } else {
    // Fallback straight corridor so debug still shows something useful.
    const double length = std::max(0.0, config.front_driving_max_s_m);
    regions->front_driving_area = {
        OffsetPoint(bumper, tractor.heading, 0.0, driving_half_width),
        OffsetPoint(bumper, tractor.heading, 0.0, -driving_half_width),
        OffsetPoint(bumper, tractor.heading, length, -driving_half_width),
        OffsetPoint(bumper, tractor.heading, length, driving_half_width)};
  }

  // 4) Rear corridor along ego history, width = ego+left+right lanes.
  // History stays in world for debug; the corridor is paved in loc.
  const double rear_half_width =
      0.5 * config.rear_lane_count * lane_width;
  if (world_model->HasEgoHistoryPath()) {
    const auto loc_history = HistoryPointsToLocFrame(
        world_model->QueryEgoHistoryPath().points, ego);
    regions->ego_rear_area = BuildPathCorridor(
        loc_history, rear_half_width, std::numeric_limits<double>::infinity(),
        0.0, false);
  }

  // 5/6) Side bands; 7/8) high-risk bands.
  const double side_outer =
      half_w + config.side_adjacent_lane_count * lane_width;
  const double high_risk_outer = half_w + config.high_risk_lateral_m;
  auto BuildSide = [&](bool left, double lon_extend, double outer,
                       geom::Polygon2D* out) {
    const double sign = left ? 1.0 : -1.0;
    const double inner = sign * half_w;
    const double outer_lat = sign * outer;
    geom::Polygon2D tractor_strip =
        BuildLateralStrip(tractor, lon_extend, inner, outer_lat);
    if (!use_dual_body || !regions->has_trailer) {
      *out = std::move(tractor_strip);
      return;
    }
    const double trailer_inner = sign * trailer.half_width_m;
    const double trailer_outer =
        sign * (trailer.half_width_m + (outer - half_w));
    geom::Polygon2D trailer_strip =
        BuildLateralStrip(trailer, lon_extend, trailer_inner, trailer_outer);
    *out = MergeTwoPolygons(tractor_strip, trailer_strip);
  };

  BuildSide(true, config.side_longitudinal_extend_m, side_outer,
            &regions->ego_left_area);
  BuildSide(false, config.side_longitudinal_extend_m, side_outer,
            &regions->ego_right_area);
  BuildSide(true, 0.0, high_risk_outer, &regions->ego_left_high_risk_area);
  BuildSide(false, 0.0, high_risk_outer, &regions->ego_right_high_risk_area);

  // 9/10) Crossing: base at bumper covering ego-lane half, spreading forward.
  const double crossing_v_mps =
      std::max(0.0, config.crossing_max_speed_kph) * kKphToMps;
  const double crossing_length = std::min(
      config.crossing_length_cap_m,
      std::max(config.crossing_length_min_m,
               ego_speed * config.crossing_ttc_sec));
  const double crossing_base = driving_half_width;
  const double crossing_far =
      crossing_base + crossing_v_mps * config.crossing_ttc_sec;
  regions->left_crossing_area = BuildSpreadingHalfCrossing(
      bumper, tractor.heading, crossing_length, crossing_base, crossing_far,
      true);
  regions->right_crossing_area = BuildSpreadingHalfCrossing(
      bumper, tractor.heading, crossing_length, crossing_base, crossing_far,
      false);

  // 11/12) Cut-in: one adjacent lane, from bumper forward. When a lead is
  // present, stop at the lead rear so vehicles already past the lead are
  // outside this ROI.
  double cut_in_length = std::min(
      config.cut_in_max_length_m,
      std::max(config.cut_in_min_length_m, ego_speed * config.cut_in_time_sec));
  if (config.cut_in_clamp_to_lead) {
    double lead_bound_m = 0.0;
    if (LeadRearDistanceFromBumper(frame->input_snapshot(), ego,
                                   tractor.front_offset_m,
                                   config.cut_in_lead_bound_margin_m,
                                   &lead_bound_m)) {
      cut_in_length = std::min(cut_in_length, std::max(0.0, lead_bound_m));
    }
  }
  const double cut_in_outer =
      half_w + config.cut_in_adjacent_lane_count * lane_width;
  regions->left_front_cut_in_area = BuildSideCutIn(
      bumper, tractor.heading, cut_in_length, half_w, cut_in_outer, true);
  regions->right_front_cut_in_area = BuildSideCutIn(
      bumper, tractor.heading, cut_in_length, half_w, cut_in_outer, false);

  regions->valid = regions->HasBody();
  world_model->has_ego_region_map = regions->valid;
  if (!regions->valid) {
    regions->invalid_reason = "empty_body";
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
