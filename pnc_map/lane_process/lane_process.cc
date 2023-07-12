/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "lane_process.h"
#include "pnc_map/pnc_map_gflags/pnc_map_gflags.h"

#include "common/logger/logger.h"
#include "common/math/math_utils.h"
#include "common/math/vec2d.h"
#include <algorithm>
#include <limits>
#include <fstream>

namespace deepway {
namespace pnc_map {

bool LaneProcess::Process(
    const pnc::LaneMark &left_lanemark,
    const pnc::LaneMark &right_lanemark,
    const pnc::LaneInfo &lane_info,
    ReferenceLine &navigation_lane) {
    ADEBUG << "LaneProcess : start!";
    if (!left_lanemark.has_curve_vehicle_coord() || !right_lanemark.has_curve_vehicle_coord()) {
        AERROR << "LaneProcess : curve param is missing!";
        return false;
    }

    bool is_quality_high = !((lane_info.leftline_quality() == 2 || lane_info.leftline_quality() == 3) ^
                            (lane_info.rightline_quality() == 2 || lane_info.rightline_quality() == 3));

    if (!is_quality_high && FLAGS_use_side_lane) {
        if (!ConvertSideLaneMarkerToPath(left_lanemark, right_lanemark, lane_info, navigation_lane)) {
            AERROR << "LaneProcess : lane generation on side failed!";
            return false;
        }
    } else if (!ConvertLaneMarkerToPath(left_lanemark, right_lanemark, navigation_lane)) {
        // debug_buffer.debug_str += "Lane :" + std::string(lane_id) + " generate path failed!!! \n";
        AERROR << "LaneProcess : lane generation failed!";
        return false;
    }

    return true;
}

bool LaneProcess::ConvertLaneMarkerToPath(
    const pnc::LaneMark &left_lanemark,
    const pnc::LaneMark &right_lanemark,
    ReferenceLine &navigation_lane) {
    const auto &left_lane = left_lanemark.curve_vehicle_coord();
    const auto &right_lane = right_lanemark.curve_vehicle_coord();

    float lane_start = std::max(left_lane.start(), right_lane.start());
    float lane_end = std::min(left_lane.end(), right_lane.end());
    float lane_delta_x = lane_end - lane_start;
    if (lane_delta_x <= 50) {
        // ::apollo::os::computing::AlarmController::Instance()->Publish(
        //     "RELATIVE_MAP", "W_PNC_RM_LANEMARK_TOO_SHORT", "lane too short");
        AERROR << "LaneProcess : lane distance is too short! Dist: " << lane_delta_x;
        // return false;
    }
    if (lane_start >= lane_end) {
        // ::apollo::os::computing::AlarmController::Instance()->Publish(
        //     "RELATIVE_MAP", "W_PNC_RM_LANEMARK_TOO_SHORT", "lane marking end point before starting point");
        AERROR << "LaneProcess : start pos is further than end pos! Pos_s : " << lane_start
                                  << ", Pose_e : " << lane_end;
        return false;
    }
    if (lane_start > 20) {
        // ::apollo::os::computing::AlarmController::Instance()->Publish(
        //     "RELATIVE_MAP", "W_PNC_RM_LANEMARK_FARAWAY", "lane marking start point too far");
        AERROR << "LaneProcess : start pos is far away from vehicle! Pos_start : " << lane_start;
    }

    // path generation
    auto* path = new pnc::Path;
    auto* ref_curve = new pnc::CubicCurve;

    // path function: y = c3*x^3 + c2*x^2 + c1*x + c0
    double path_c0 = (left_lane.c0() + right_lane.c0()) * 0.5;
    double path_c1 = (left_lane.c1() + right_lane.c1()) * 0.5;
    double path_c2 = (left_lane.c2() + right_lane.c2()) * 0.5;
    double path_c3 = (left_lane.c3() + right_lane.c3()) * 0.5;

    ref_curve->set_c0(path_c0);
    ref_curve->set_c1(path_c1);
    ref_curve->set_c2(path_c2);
    ref_curve->set_c3(path_c3);
    ref_curve->set_start(lane_start);
    ref_curve->set_end(lane_end);
    double accumulated_s = 0;
    std::vector<float> lane_to_lane_width;

    for (float x = lane_start; x < lane_end; x += 1.0) {
        auto *point = path->add_path_point();
        if (!AddPathPoint(*ref_curve, x, accumulated_s, path, point)) {
            break;
        }

        // 1 计算每个点到边线的距离【为了求解方便，直接算同一x时的y的差值】，分离离散点
        // 2 判断是否需要重新生成引导线，如果需要，将这部分离散点重新生成【用ConvertSideLaneMarkerToPath中的方法】
        if (FLAGS_use_side_lane_in_lane_change) {
            float left_lane_y =
                EvaluateCubicPolynomial(left_lane.c0(), left_lane.c1(), left_lane.c2(), left_lane.c3(), x);
            float right_lane_y =
                EvaluateCubicPolynomial(right_lane.c0(), right_lane.c1(), right_lane.c2(), right_lane.c3(), x);
            lane_to_lane_width.push_back(left_lane_y - right_lane_y);
        }
    }

#if TEST_RELATIVE_MAP
    pnc::Path right_path;
    pnc::Path left_path;
    pnc::CubicCurve r_ref_curve;
    pnc::CubicCurve l_ref_curve;
    double r_accumulated_s = 0;
    double l_accumulated_s = 0;

    r_ref_curve.set_c0(right_lane.c0());
    r_ref_curve.set_c1(right_lane.c1());
    r_ref_curve.set_c2(right_lane.c2());
    r_ref_curve.set_c3(right_lane.c3());

    l_ref_curve.set_c0(left_lane.c0());
    l_ref_curve.set_c1(left_lane.c1());
    l_ref_curve.set_c2(left_lane.c2());
    l_ref_curve.set_c3(left_lane.c3());

    for (float x = lane_start; x < lane_end; x += 1.0) {
        pnc::PathPoint *r_point = right_path.add_path_point();
        pnc::PathPoint *l_point = left_path.add_path_point();
        AddPathPoint(r_ref_curve, x, r_accumulated_s, &right_path, r_point);
        AddPathPoint(l_ref_curve, x, l_accumulated_s, &left_path, l_point);
    }

    SavePointsToLocal("right_lane.txt", right_path);
    SavePointsToLocal("left_lane.txt", left_path);
    SavePointsToLocal("original_points.txt", *path);
#endif

    if (FLAGS_use_side_lane_in_lane_change) {
        ADEBUG << "FLAGS_use_side_lane_in_lane_change" << FLAGS_use_side_lane_in_lane_change;
        int first_nomal_index = 0;
        if (!isLaneWidthNormal(lane_to_lane_width, first_nomal_index)) {
            ReplaceAbnomalPathPoint(left_lane, right_lane, path, first_nomal_index);
        }
    }

#if TEST_RELATIVE_MAP
    SavePointsToLocal("modified_points.txt", *path);
#endif

    std::vector<pnc::PathPoint> path_points(path->mutable_path_point()->begin(), path->mutable_path_point()->end());
    navigation_lane.set_path_points(std::move(path_points));
    delete path;
    delete ref_curve;

    return true;
}

// 靠近原点的n个点宽度小于：double offset_width = FLAGS_lane_width_in_process_lane_change;
// 只处理靠近原点的异常值，即如果是车道消亡，则不会被处理
bool LaneProcess::isLaneWidthNormal(const std::vector<float> &lane_to_lane_width, int &first_nomal_index) {
    float offset_width = FLAGS_lane_width_in_process_lane_change;
    int n = 2;
    int count = 0;
    for (size_t i = 0; i < lane_to_lane_width.size(); i++) {
        if (lane_to_lane_width[i] < offset_width) {
            count++;
        } else {
            if (count >= n) {
                first_nomal_index = i;
                return false;
            } else {
                return true;
            }
        }
    }

    return true;
}

// 1 use first normal point position to get displace side lane
// the displace side lane should contain the first normal point
// y = c3 *x^3 + c2*x^2 + c1*x + (c0 + offset) 代入第一个正常点求解平移量diff
// 2 recaculate abnormal path points
// 3 TODO: if the junction point should be considered
void LaneProcess::ReplaceAbnomalPathPoint(
    const pnc::CubicCurve &left_lane,
    const pnc::CubicCurve &right_lane,
    pnc::Path *path,
    int first_normal_index) {
    // determine which lane will be used to get path
    // 取第一个正常点x，y绝对值更小的那条为目标参考线
    pnc::CubicCurve ref_lane;
    float x = path->path_point(first_normal_index).x();
    float y = path->path_point(first_normal_index).y();

    // float left_lane_y = EvaluateCubicPolynomial(left_lane.c0(), left_lane.c1(), left_lane.c2(), left_lane.c3(), x);
    // float right_lane_y = EvaluateCubicPolynomial(right_lane.c0(), right_lane.c1(), right_lane.c2(), right_lane.c3(),
    // x); update left_lane_c0 = left_lane.c0() + left_offset update right_lane_c0 = right_lane.c0() + right_offset
    float left_offset = y - left_lane.c0() - left_lane.c1() * x - left_lane.c2() * x * x - left_lane.c3() * x * x * x;
    float right_offset =
        y - right_lane.c0() - right_lane.c1() * x - right_lane.c2() * x * x - right_lane.c3() * x * x * x;

    float original_path_y = EvaluateCubicPolynomial(
        left_lane.c0() + right_lane.c0(),
        left_lane.c1() + right_lane.c1(),
        left_lane.c2() + right_lane.c2(),
        left_lane.c3() + right_lane.c3(),
        0);

    if (original_path_y < 0) {
        ref_lane = right_lane;
        ref_lane.set_c0(right_lane.c0() + right_offset);
    } else {
        ref_lane = left_lane;
        ref_lane.set_c0(left_lane.c0() + left_offset);
    }

    // repalce abnormal path points
    double accumulated_s = 0;
    for (int i = 0; i < first_normal_index; i++) {
        auto *point = path->mutable_path_point(i);
        AddPathPoint(ref_lane, point->x(), accumulated_s, path, point);
    }
}

bool LaneProcess::ConvertSideLaneMarkerToPath(
    const pnc::LaneMark &left_lanemark,
    const pnc::LaneMark &right_lanemark,
    const pnc::LaneInfo &lane_info,
    ReferenceLine &navigation_lane) {
    const auto &side_lane = (lane_info.leftline_quality() == 2 || lane_info.leftline_quality() == 3)
        ? left_lanemark.curve_vehicle_coord()
        : right_lanemark.curve_vehicle_coord();
    const auto &is_left_lane = (lane_info.leftline_quality() == 2 || lane_info.leftline_quality() == 3) ? true : false;

    const auto &left_lane = left_lanemark.curve_vehicle_coord();
    const auto &right_lane = right_lanemark.curve_vehicle_coord();

    float lane_start = side_lane.start();
    float lane_end = side_lane.end();
    float lane_delta_x = lane_end - lane_start;
    if (lane_delta_x <= 50) {
        // ::apollo::os::computing::AlarmController::Instance()->Publish(
        //     "RELATIVE_MAP", "W_PNC_RM_LANEMARK_TOO_SHORT", "lane too short");
        AERROR << "LaneProcess : lane distance is too short! Dist: " << lane_delta_x;
        // return false;
    }
    if (lane_start >= lane_end) {
        // ::apollo::os::computing::AlarmController::Instance()->Publish(
        //     "RELATIVE_MAP", "W_PNC_RM_LANEMARK_TOO_SHORT", "lane marking end point before starting point");
        AERROR << "LaneProcess : start pos is further than end pos! Pos_s : " << lane_start
                                  << ", Pose_e : " << lane_end;
        return false;
    }
    if (lane_start > 20) {
        // ::apollo::os::computing::AlarmController::Instance()->Publish(
        //     "RELATIVE_MAP", "W_PNC_RM_LANEMARK_FARAWAY", "lane marking start point too far");
        AERROR << "LaneProcess : start pos is far away from vehicle! Pos_start : " << lane_start;
    }

    // path generation
    auto* path = new pnc::Path;
    auto* ref_curve = new pnc::CubicCurve;

    // double offset_width = 1.3;
    double offset_width =
        pnc::Clamp((left_lane.c0() - right_lane.c0()) * 0.5, 1.5, FLAGS_side_lane_offset_width);

    double path_c0 = (is_left_lane) ? side_lane.c0() - offset_width : side_lane.c0() + offset_width;

    double path_c1 = side_lane.c1();
    double path_c2 = side_lane.c2();
    double path_c3 = side_lane.c3();

    ref_curve->set_c0(path_c0);
    ref_curve->set_c1(path_c1);
    ref_curve->set_c2(path_c2);
    ref_curve->set_c3(path_c3);
    ref_curve->set_start(lane_start);
    ref_curve->set_end(lane_end);
    double accumulated_s = 0;
    for (float x = lane_start; x < lane_end; x += 1.0) {
        auto *point = path->add_path_point();
        if (!AddPathPoint(*ref_curve, x, accumulated_s, path, point)) {
            break;
        }
    }

    std::vector<pnc::PathPoint> path_points(path->mutable_path_point()->begin(), path->mutable_path_point()->end());
    navigation_lane.set_path_points(std::move(path_points));
    delete path;
    delete ref_curve;

    return true;
}

// add point until accumulated_s is enough
bool LaneProcess::AddPathPoint(
    const pnc::CubicCurve &lane,
    const double x,
    double &accumulated_s,
    pnc::Path *path,
    pnc::PathPoint *point) {
    // auto *point = path->add_path_point();
    float y = EvaluateCubicPolynomial(lane.c0(), lane.c1(), lane.c2(), lane.c3(), x);
    point->set_x(x);
    point->set_y(y);

    // if accumulated s is meaningful for path?
    if (path->path_point_size() > 1) {
        auto &pre_point = path->path_point(path->path_point_size() - 2);
        accumulated_s += std::hypot(x - pre_point.x(), y - pre_point.y());
    }
    point->set_s(accumulated_s);
    double dtheta = std::atan2(3 * lane.c3() * x * x + 2 * lane.c2() * x + lane.c1(), 1);
    point->set_theta(dtheta);
    point->set_kappa(GetKappa(lane.c1(), lane.c2(), lane.c3(), x));
    const double k1 = GetKappa(lane.c1(), lane.c2(), lane.c3(), x - 0.0001);
    const double k2 = GetKappa(lane.c1(), lane.c2(), lane.c3(), x + 0.0001);
    const double dkappa = (k2 - k1) / 0.0002;
    point->set_dkappa(dkappa);
    if (accumulated_s > FLAGS_max_navigation_length) {
        return false;
    }

    return true;
}

double LaneProcess::EvaluateCubicPolynomial(
    const double c0,
    const double c1,
    const double c2,
    const double c3,
    const double x) const {
    return ((c3 * x + c2) * x + c1) * x + c0;
}

double LaneProcess::GetKappa(const double c1, const double c2, const double c3, const double x) {
    const double dy = 3 * c3 * x * x + 2 * c2 * x + c1;
    const double d2y = 6 * c3 * x + 2 * c2;
    return d2y / std::pow((1 + dy * dy), 1.5);
}

#if TEST_RELATIVE_MAP
// file_name: *.txt
void LaneProcess::SavePointsToLocal(const std::string &file_name, const pnc::Path &lane) {
    // reference
    char path[200];
    if (!getcwd(path, 200)) {
        AERROR << "SavePointsToLocal: open path failed";
        return;
    }
    std::string p_str(path);
    p_str += "/";
    p_str += file_name;
    AERROR << "SavePointsToLocal: open path: " << p_str;
    FILE *f = fopen(p_str.c_str(), "wt+");
    std::ofstream out1(p_str.c_str(), std::ios::trunc);
    for (auto &p : lane.path_point()) {
        fprintf(f, "%lf %lf %lf %lf\r\n", p.x(), p.y(), p.theta(), p.kappa());
    }
    fclose(f);
}
#endif

}  // namespace pnc_map
}  // namespace deepway
