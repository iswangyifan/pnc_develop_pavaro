/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#pragma once

#include "common/occ/type.h"

namespace deepway {
namespace pnc {
namespace occ {

Eigen::Vector2d ToEigen(const OccPoint& p);

OccPoint ToOccPoint(const Eigen::Vector2d& p);

double IntersectionArea(
    const OccPolygon& a,
    const OccPolygon& b);

double Precision(
    const OccPolygon& poly,
    const OBB& box);

bool Inside(
    const Eigen::Vector2d& p,
    const Eigen::Vector2d& n,
    double d);

Eigen::Vector2d Intersect(
    const Eigen::Vector2d& a,
    const Eigen::Vector2d& b,
    const Eigen::Vector2d& n,
    double d);

double AngleDiff(
    const Eigen::Vector2d& a,
    const Eigen::Vector2d& b);
    
} // namespace occ
} // namespace pnc
} // namespace deepway
