/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#pragma once

#include "em_lane.pb.h"
#include "truck_state.pb.h"
#include "pnc_map/reference_line.h"
#include <list>
#include <memory>
#include <utility>

#define TEST_RELATIVE_MAP 0

namespace deepway {
namespace pnc_map {

class LaneProcess {
public:
    LaneProcess() = default;
    ~LaneProcess() = default;

    static std::shared_ptr<LaneProcess> GetInstance() {
        static auto instance = std::make_shared<LaneProcess>();
        return instance;
    }

    bool Process(
        const pnc::LaneMark &left_lanemark,
        const pnc::LaneMark &right_lanemark,
        const pnc::LaneInfo &lane_info,
        ReferenceLine &navigation_lane);

private:
    bool ConvertLaneMarkerToPath(
        const pnc::LaneMark &nearest_left_lane,
        const pnc::LaneMark &nearest_right_lane,
        ReferenceLine &navigation_lane);

    bool ConvertSideLaneMarkerToPath(
        const pnc::LaneMark &nearest_left_lane,
        const pnc::LaneMark &nearest_right_lane,
        const pnc::LaneInfo &lane_info,
        ReferenceLine &navigation_lane);

    double GetKappa(const double c1, const double c2, const double c3, const double x);
    double EvaluateCubicPolynomial(const double c0, const double c1, const double c2, const double c3, const double x)
        const;
    bool isLaneWidthNormal(const std::vector<float>& lane_to_lane_width, int& first_nomal_index);
    bool AddPathPoint(const pnc::CubicCurve &lane, const double x, double& accumulated_s,
        pnc::Path* path,
        pnc::PathPoint* point);
    void ReplaceAbnomalPathPoint(
        const pnc::CubicCurve &left_lane,
        const pnc::CubicCurve &right_lane,
        pnc::Path* path,
        int first_normal_index);

#if TEST_RELATIVE_MAP
    void SavePointsToLocal(const std::string& file_name, const pnc::Path& lane);
#endif
};

}  // namespace pnc_map
}  // namespace deepway
