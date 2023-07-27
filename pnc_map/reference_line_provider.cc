/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "pnc_map/reference_line_provider.h"

#include "common/logger/logger.h"
#include "common/truck_state/truck_state_provider.h"
#include "pnc_map/data_pool.h"

namespace deepway {
namespace pnc_map {

bool ReferenceLineProvider::CreateReferenceLines(
    const std::shared_ptr<pnc::EmLanes>& em_lines,
    std::list<ReferenceLine>* reference_lines) {
  auto get_lane_mark = [&](pnc::LaneMark& lane_mark, int id) {
    bool found = false;
    for (const auto& tmp : em_lines->lane_mark()) {
      if (tmp.id() == id) {
        found = true;
        lane_mark = tmp;
        break;
      }
    }

    return found;
  };

  if (!reference_lines) {
    AERROR << "reference_lines is nullptr!";
    return false;
  }

  reference_lines->clear();
  auto lane_process = pnc_map::LaneProcess::GetInstance();

  for (const auto& lane : em_lines->lane_info()) {
    ReferenceLine ref_line{};

    // get lane id
    int lane_id = lane.lane_id();
    int left_id = lane.leftline_id();
    int right_id = lane.rightline_id();

    // get side lane marks
    pnc::LaneMark left_lm, right_lm;
    bool can_get_left = get_lane_mark(left_lm, left_id);
    bool can_get_right = get_lane_mark(right_lm, right_id);
    if (!can_get_left || !can_get_right) {
      AERROR << "Lane " << lane_id << " get left or right lanemark failed.";
      continue;
    }

    // lane process
    if (!lane_process->Process(left_lm, right_lm, lane, ref_line)) {
      // ::apollo::os::computing::AlarmController::Instance()->Publish(
      //     "RELATIVE_MAP", "W_PNC_RM_LANE_GENERATE_FAILED", "generate
      //     centerline failed!!");
      AERROR << "Current lane " << lane_id << " generate centerline failed.";
      continue;
    }

    ref_line.set_id(std::to_string(lane_id));
    auto left_lane =
        std::find_if(em_lines->lane_info().begin(), em_lines->lane_info().end(),
                     [&](const pnc::LaneInfo& l) {
                       return l.lane_order() == lane.lane_order() + 1;
                     });
    auto has_left_lane = left_lane != em_lines->lane_info().end();
    auto right_lane =
        std::find_if(em_lines->lane_info().begin(), em_lines->lane_info().end(),
                     [&](const pnc::LaneInfo& l) {
                       return l.lane_order() == lane.lane_order() - 1;
                     });
    auto has_right_lane = right_lane != em_lines->lane_info().end();
    ref_line.set_left_lane_id(has_left_lane ? std::to_string(left_lane->lane_id()) : "");
    ref_line.set_right_lane_id(has_right_lane ? std::to_string(right_lane->lane_id()) : "");
    ref_line.set_lane_width(lane.width());
    ref_line.set_left_road_width(has_left_lane ? left_lane->width() : 10.0);
    ref_line.set_right_road_width(has_right_lane ? right_lane->width() : 10.0);
    ref_line.set_min_speed_limit(lane.min_speed_limit());
    ref_line.set_max_speed_limit(lane.max_speed_limit());
    ref_line.set_left_lane_marking_type(left_lm.type());
    ref_line.set_right_lane_marking_type(right_lm.type());
    ref_line.set_restricted_lane_type(lane.restricted_lane_type());
    ref_line.set_lane_order(lane.lane_order());
    ref_line.set_is_emergency_lane(lane.lane_type() == pnc::LaneType::LAT_EMERGENCY);
    ref_line.set_is_death_lane(lane.is_lane_ending());
    ref_line.set_is_recommended_lane(false);  // will be deleted !!!

    ref_line.AddSpeedLimit(0.0, ref_line.length(), lane.max_speed_limit());
    reference_lines->emplace_back(ref_line);
  }

  DataPool::Instance()->set_reference_lines(*reference_lines);
  return true;
}

}  // namespace pnc_map
}  // namespace deepway
