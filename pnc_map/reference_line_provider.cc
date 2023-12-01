/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "pnc_map/reference_line_provider.h"
#include "pnc_map/pnc_map_gflags/pnc_map_gflags.h"

#include "common/logger/logger.h"
#include "common/time/time.h"
#include "common/util/coordinate.h"
#include "pnc_map/data_pool.h"

namespace deepway {
namespace pnc_map {

bool ReferenceLineProvider::CreateReferenceLines(
    const std::shared_ptr<pnc::EmLanes>& em_lanes,
    const pnc::LocalizePose& pnc_loc,
    std::list<ReferenceLine>* reference_lines) {
  auto get_lane_mark = [&](int id, pnc::LaneMark* const lane_mark) {
    bool found = false;
    for (const auto& tmp_lane_mark : em_lanes->lane_mark()) {
      if (tmp_lane_mark.id() == id) {
        found = true;
        *lane_mark = tmp_lane_mark;
        break;
      }
    }

    return found;
  };

  auto get_road_width = [&](int lane_order) {
    double left_road_width = 0.0;
    double right_road_width = 0.0;
    for (const auto& lane_info : em_lanes->lane_info()) {
      if (lane_order > lane_info.lane_order()) { // right
        right_road_width += lane_info.width();
      } else if (lane_order < lane_info.lane_order()) { // left
        left_road_width += lane_info.width();
      } else { // current
        left_road_width += 0.5 * lane_info.width();
        right_road_width += 0.5 * lane_info.width();
      }
    }
    std::pair<double, double> res = std::make_pair(left_road_width, right_road_width);
    return res;
  };

  if (!reference_lines) {
    AERROR << "reference_lines is nullptr!";
    return false;
  }

  auto start = pnc::Time::NowInSeconds();
  reference_lines->clear();

  static uint64_t seq = 0;
  pnc::LocalizePose em_loc;
  em_loc.x = em_lanes->em_pose().x();
  em_loc.y = em_lanes->em_pose().y();
  em_loc.heading = em_lanes->em_pose().theta();
  lane_process_.UpdateTrackingUnits(seq++, em_loc, pnc_loc);
  
  for (const auto& lane_info : em_lanes->lane_info()) {
    ReferenceLine reference_line{};

    // get lane id
    int lane_id = lane_info.lane_id();
    int left_lane_mark_id = lane_info.leftline_id();
    int right_lane_mark_id = lane_info.rightline_id();

    // get side lane marks
    pnc::LaneMark left_lane_mark, right_lane_mark;
    bool has_left_lane_mark = get_lane_mark(left_lane_mark_id, &left_lane_mark);
    bool has_right_lane_mark = get_lane_mark(right_lane_mark_id, &right_lane_mark);
    if (!has_left_lane_mark || !has_right_lane_mark) {
      AERROR << "Lane " << lane_id << " get left or right lanemark failed.";
      continue;
    }

    // lane process
    if (!lane_process_.Process(left_lane_mark, right_lane_mark, lane_info, &reference_line)) {
      AERROR << "Current lane " << lane_id << " generate centerline failed.";
      continue;
    }

    reference_line.set_id(std::to_string(lane_id));
    auto left_lane =
        std::find_if(em_lanes->lane_info().begin(), em_lanes->lane_info().end(),
                     [&](const pnc::LaneInfo& temp_lane_info) {
                       return temp_lane_info.lane_order() == lane_info.lane_order() + 1;
                     });
    bool has_left_lane = left_lane != em_lanes->lane_info().end();

    auto right_lane =
        std::find_if(em_lanes->lane_info().begin(), em_lanes->lane_info().end(),
                     [&](const pnc::LaneInfo& temp_lane_info) {
                       return temp_lane_info.lane_order() == lane_info.lane_order() - 1;
                     });
    bool has_right_lane = right_lane != em_lanes->lane_info().end();

    reference_line.set_left_lane_id(has_left_lane ? std::to_string(left_lane->lane_id()) : "");
    reference_line.set_right_lane_id(has_right_lane ? std::to_string(right_lane->lane_id()) : "");
    reference_line.set_lane_width(lane_info.width());
    auto road_width = get_road_width(lane_info.lane_order());
    reference_line.set_left_road_width(road_width.first);
    reference_line.set_right_road_width(road_width.second);
    reference_line.set_min_speed_limit(lane_info.min_speed_limit() / 3.6);
    reference_line.set_max_speed_limit(lane_info.max_speed_limit() / 3.6);
    reference_line.set_left_lane_marking_type(left_lane_mark.type());
    reference_line.set_right_lane_marking_type(right_lane_mark.type());
    reference_line.set_restricted_lane_type(lane_info.restricted_lane_type());
    reference_line.set_lane_order(lane_info.lane_order());
    reference_line.set_is_emergency_lane(lane_info.lane_type() == pnc::LaneType::LAT_EMERGENCY);
    reference_line.set_is_death_lane(lane_info.is_lane_ending());
    //TODO(mpt): get from map egine
    reference_line.set_is_recommended_lane(false);  // will be deleted !!!

    if (lane_info.hdmap_lane_data_size()) {
      auto vaild_cnt = 0;
      for (auto i = 0; i < lane_info.hdmap_lane_data_size(); ++i) {
        auto const& left_pts =
            lane_info.hdmap_lane_data()[i].left_linemarking().pts_vehicle_coord();
        auto const& right_pts =
            lane_info.hdmap_lane_data()[i].right_linemarking().pts_vehicle_coord();
        if (left_pts.size() != 2 || right_pts.size() != 2) {
          continue;
        }
        double speed_limit = lane_info.hdmap_lane_data()[i].max_speed_limit();
        pnc::RestrictedLaneType restricted_lane_type =
            lane_info.hdmap_lane_data()[i].restricted_lane_type();
        pnc::LaneMarkingType left_lane_marking_type =
            lane_info.hdmap_lane_data()[i].left_linemarking().line_type();
        pnc::LaneMarkingType right_lane_marking_type =
            lane_info.hdmap_lane_data()[i].right_linemarking().line_type();
        auto unit_start_x = 0.5 * (left_pts[0].x() + right_pts[0].x());
        auto unit_start_y = 0.5 * (left_pts[0].y() + right_pts[0].y());
        auto unit_start_s =
            reference_line.GetReferencePoint(unit_start_x, unit_start_y).s();
        auto unit_end_x = 0.5 * (left_pts[1].x() + right_pts[1].x());
        auto unit_end_y = 0.5 * (left_pts[1].y() + right_pts[1].y());
        auto unit_end_s =
            reference_line.GetReferencePoint(unit_end_x, unit_end_y).s();
        if (vaild_cnt++ == 0) {
          unit_start_s = 0.0;
        }
        reference_line.AddLaneMarkingType(unit_start_s, left_lane_marking_type,
                                          right_lane_marking_type);
        reference_line.AddRestrictedLaneType(unit_start_s,
                                             restricted_lane_type);
        if (unit_end_s >= reference_line.length()) {
          reference_line.AddSpeedLimit(unit_start_s, reference_line.length(),
                                       speed_limit / 3.6);
          break;
        }
        reference_line.AddSpeedLimit(unit_start_s, unit_end_s,
                                     speed_limit / 3.6);
      }
    } else {
      reference_line.AddSpeedLimit(0.0, reference_line.length(),
                                   lane_info.max_speed_limit() / 3.6);
    }
    reference_lines->emplace_back(reference_line);
  }

  time_delay_ms_ = (pnc::Time::NowInSeconds() - start) * 1000.0;
  ADEBUG << "Cost Time of Reference Line Provider is: " << time_delay_ms_ << "ms";

  DataPool::Instance()->set_reference_lines(*reference_lines);
  return true;
}

}  // namespace pnc_map
}  // namespace deepway
