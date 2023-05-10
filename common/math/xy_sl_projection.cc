/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/math/xy_sl_projection.h"

#include "common/logger/logger.h"

namespace deepway {
namespace pnc {

using Polyline = std::vector<Vec2d>;

double xy2sla(const Vec2d &point, const Vec2d &begin, const Vec2d &end,
              double *s, double *l, double *angle) {
  Vec2d v1 = point - begin;
  double v1_length = v1.Length();
  Vec2d v2 = end - begin;

  double v2_length = v2.Length();
  ACHECK(v2_length > kMathEpsilon);
  *l = v2.CrossProd(v1) / v2_length;
  *s = v2.InnerProd(v1) / v2_length;

  if (*s < 0) {
    *angle = std::abs(NormalizeAngle(v1.Angle() - v2.Angle()));
    return std::copysign(v1_length, *l);
  } else if (*s > v2_length) {
    *angle =
        std::abs(NormalizeAngle((begin - end).Angle() - (point - end).Angle()));
    return std::copysign((point - end).Length(), *l);
  } else {
    *angle = M_PI_2;
    return *l;
  }
}

void xyi2sli(const Vec2d &point, int32_t lower_i, int32_t upper_i,
             const Polyline &polyline, double *s, double *l, int32_t *index) {
  ACHECK(lower_i < upper_i);
  ACHECK(lower_i >= 0 && lower_i <= static_cast<int32_t>(polyline.size()) - 2);
  ACHECK(upper_i >= 1 && upper_i <= static_cast<int32_t>(polyline.size()) - 1);
  double accumulated_len = 0.0;
  double min_signed_distance = std::numeric_limits<double>::max();
  double min_angle = std::numeric_limits<double>::max();
  double min_s = 0.0;
  double min_l = 0.0;
  int32_t min_index = lower_i;
  for (int32_t i = lower_i + 1; i <= upper_i; ++i) {
    Vec2d v = polyline.at(i - 1) - polyline.at(i);
    if (v.Length() < kMathEpsilon) break;
    double seg_s, seg_l, seg_angle;
    double signed_dist = xy2sla(point, polyline.at(i - 1), polyline.at(i),
                                &seg_s, &seg_l, &seg_angle);
    if (((std::fabs(signed_dist - min_signed_distance) < kMathEpsilon) &&
         seg_angle < min_angle) ||
        std::abs(signed_dist) < std::abs(min_signed_distance)) {
      min_signed_distance = signed_dist;
      min_angle = seg_angle;
      min_s = accumulated_len + seg_s;
      min_l = seg_l;
      min_index = i - 1;
    }
    accumulated_len += polyline.at(i - 1).DistanceTo(polyline.at(i));
  }
  *s = min_s;
  *l = min_l;
  if (index != nullptr) *index = min_index;
}

void xy2sli(const Vec2d &point, const Polyline &polyline, double *s, double *l,
            int32_t *index) {
  xyi2sli(point, 0, polyline.size() - 1, polyline, s, l, index);
}

void xyi2slir(const Vec2d &point, int32_t lower_i, int32_t upper_i,
              const Polyline &polyline, double *s, double *l, int32_t *i,
              double *ratio) {
  xyi2sli(point, lower_i, upper_i, polyline, s, l, i);
  Vec2d v1 = point - polyline.at(*i);
  Vec2d v2 = polyline.at(*i + 1) - polyline.at(*i);
  if (v2.Length() > 0) {
    *ratio = v1.InnerProd(v2) / v2.Length() / v2.Length();
  } else {
    *ratio = 0.0;
  }
}

void xy2slir(const Vec2d &point, const Polyline &polyline, double *s, double *l,
             int32_t *i, double *ratio) {
  xyi2slir(point, 0, polyline.size() - 1, polyline, s, l, i, ratio);
}

void sl2xy(double s, double l, const Vec2d &begin, const Vec2d &end,
           Vec2d *point) {
  Vec2d vec = end - begin;
  double len = vec.Length();
  ACHECK(len > kMathEpsilon);
  *point = begin + vec * (s / len);
  *point += vec.rotate(M_PI_2) / len * l;
}

void sli2xy(double s, double l, int32_t i, const Polyline &polyline,
            Vec2d *point) {
  sl2xy(s, l, polyline.at(i), polyline.at(i + 1), point);
}

void s2xyr(double s, const Vec2d &begin, const Vec2d &end, Vec2d *point,
           double *ratio) {
  Vec2d vec = end - begin;
  double len = vec.Length();
  ACHECK(len > kMathEpsilon);
  *ratio = s / len;
  *point = begin + vec * *ratio;
}

double s2i(double s, const Polyline &polyline, int32_t *index) {
  ACHECK(polyline.size() > 1);
  double accumulated_len = 0.0;
  int32_t i = 0;
  for (i += 1; i < polyline.size(); ++i) {
    accumulated_len += polyline.at(i - 1).DistanceTo(polyline.at(i));
    if (s < accumulated_len + kMathEpsilon) {
      break;
    }
  }
  if (i == polyline.size()) {
    i -= 2;
  } else {
    --i;
  }
  *index = i;
  accumulated_len -= polyline.at(i).DistanceTo(polyline.at(i + 1));
  return accumulated_len;
}

void s2i(double s, int32_t lower_i, int32_t upper_i, const Polyline &polyline,
         const std::vector<double> &accumulated_s, int32_t *index) {
  ACHECK(polyline.size() > 1 && accumulated_s.size() == polyline.size());
  ACHECK(lower_i < upper_i);
  ACHECK(lower_i >= 0 && lower_i <= static_cast<int32_t>(polyline.size()) - 2);
  ACHECK(upper_i >= 1 && upper_i <= static_cast<int32_t>(polyline.size()) - 1);
  if (s < accumulated_s.at(lower_i) + kMathEpsilon) {
    *index = lower_i;
  } else if (s > accumulated_s.at(upper_i) - kMathEpsilon) {
    *index = upper_i - 1;
  } else {
    auto iter = std::upper_bound(accumulated_s.begin() + lower_i,
                                 accumulated_s.begin() + upper_i + 1, s);
    *index = std::distance(accumulated_s.begin(), iter) - 1;
    ACHECK(*iter > s);
    ACHECK(*index >= lower_i && *index < upper_i);
  }
}

void s2i(double s, const Polyline &polyline,
         const std::vector<double> &accumulated_s, int32_t *index) {
  s2i(s, 0, static_cast<int32_t>(polyline.size()) - 1, polyline, accumulated_s,
      index);
}

void s2xyir(double s, const Polyline &polyline, Vec2d *point, int32_t *index,
            double *ratio) {
  double accumulated_len = s2i(s, polyline, index);
  s2xyr(s - accumulated_len, polyline.at(*index), polyline.at(*index + 1),
        point, ratio);
}

void si2xyir(double s, int32_t lower_i, int32_t upper_i,
             const Polyline &polyline, const std::vector<double> &accumulated_s,
             Vec2d *point, int32_t *index, double *ratio) {
  s2i(s, lower_i, upper_i, polyline, accumulated_s, index);
  s2xyr(s - accumulated_s.at(*index), polyline.at(*index),
        polyline.at(*index + 1), point, ratio);
}

void s2xyir(double s, const Polyline &polyline,
            const std::vector<double> &accumulated_s, Vec2d *point,
            int32_t *index, double *ratio) {
  si2xyir(s, 0, static_cast<int32_t>(polyline.size()) - 1, polyline,
          accumulated_s, point, index, ratio);
}

}  // namespace pnc
}  // namespace deepway
