/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// Tools.cc
#include "Tools.h"

#include <algorithm>
#include <cmath>

namespace deepway {
namespace safety {

// Normalize 2D vector to unit vector (avoid division by zero)
void Vec2::normalize() {
  float len = sqrtf(x * x + y * y);
  if (len > 1e-6f) {
    x /= len;
    y /= len;
  }
}

float MathUtils::SafeDivision(float numerator, float denominator, float default_value) {
  return (denominator == 0.0f) ? default_value : numerator / denominator;
}

void MathUtils::LowPassFilter(float input, float& output, float tau, float task_period_s) {
  if (tau <= 0.0f) tau = 0.001f;
  float alpha = 1.0f - expf(-task_period_s / tau);
  if (alpha > 1.0f) alpha = 1.0f;
  output = alpha * input + (1.0f - alpha) * output;
}

float MathUtils::LinearInterpolation(float x, const float* x_table, const float* y_table, int table_size) {
  if (x <= x_table[0]) return y_table[0];
  if (x >= x_table[table_size - 1]) return y_table[table_size - 1];
  for (int i = 0; i < table_size - 1; i++) {
    if (x >= x_table[i] && x <= x_table[i + 1]) {
      float ratio = (x - x_table[i]) / (x_table[i + 1] - x_table[i]);
      return y_table[i] + ratio * (y_table[i + 1] - y_table[i]);
    }
  }
  return 0.0f;
}

float MathUtils::NormalizeAngle(float angle) {
  const float two_pi = 2.0f * M_PI_F;
  float normalized = fmodf(angle, two_pi);
  if (normalized > M_PI_F)
    normalized -= two_pi;
  else if (normalized < -M_PI_F)
    normalized += two_pi;
  return normalized;
}

void Kalman1D::Init(float init_x, float init_P, float Q, float R) {
  x_ = init_x;
  P_ = init_P;
  Q_ = Q;
  R_ = R;
  initialized_ = true;
}

float Kalman1D::Update(float z) {
  if (!initialized_) return z;

  float x_pred = x_;
  float P_pred = P_ + Q_;
  float K = P_pred / (P_pred + R_);

  x_ = x_pred + K * (z - x_pred);
  P_ = (1.0f - K) * P_pred;

  return x_;
}

void Kalman1D::Reset() {
  x_ = 0.0f;
  P_ = 1.0f;
  initialized_ = false;
}

void RectCollisionDetector::GetLinePara(float x1, float y1, float x2, float y2, float line_para[3]) {
  line_para[0] = y2 - y1;
  line_para[1] = x1 - x2;
  line_para[2] = y1 * (x2 - x1) - x1 * (y2 - y1);
}

float RectCollisionDetector::PointInLine(float x, float y, const float line_para[3]) {
  return line_para[0] * x + line_para[1] * y + line_para[2];
}

void RectCollisionDetector::GetInterval(const float rect[8], const Vec2& axis, float& minProj, float& maxProj) {
  minProj = 1e10f;
  maxProj = -1e10f;
  for (int i = 0; i < 8; i += 2) {
    Vec2 p(rect[i], rect[i + 1]);
    float proj = axis.dot(p);
    if (proj < minProj) minProj = proj;
    if (proj > maxProj) maxProj = proj;
  }
}

bool RectCollisionDetector::IsRectOverlap(const float rect1[8], const float rect2[8]) {
  const float EPS = 1e-5f;

  Vec2 edges1[4] = {Vec2(rect1[2] - rect1[0], rect1[3] - rect1[1]),
                    Vec2(rect1[6] - rect1[4], rect1[7] - rect1[5]),
                    Vec2(rect1[4] - rect1[0], rect1[5] - rect1[1]),
                    Vec2(rect1[6] - rect1[2], rect1[7] - rect1[3])};

  Vec2 edges2[4] = {Vec2(rect2[2] - rect2[0], rect2[3] - rect2[1]),
                    Vec2(rect2[6] - rect2[4], rect2[7] - rect2[5]),
                    Vec2(rect2[4] - rect2[0], rect2[5] - rect2[1]),
                    Vec2(rect2[6] - rect2[2], rect2[7] - rect2[3])};

  Vec2 axes[4];
  int axisCount = 0;
  auto addAxis = [&](const Vec2& edge) {
    Vec2 normal(-edge.y, edge.x);
    normal.normalize();
    axes[axisCount++] = normal;
  };
  addAxis(edges1[0]);
  addAxis(edges1[2]);
  addAxis(edges2[0]);
  addAxis(edges2[2]);

  for (int i = 0; i < axisCount; ++i) {
    float min1, max1, min2, max2;
    GetInterval(rect1, axes[i], min1, max1);
    GetInterval(rect2, axes[i], min2, max2);
    if (max1 < min2 - EPS || max2 < min1 - EPS) return false;
  }
  return true;
}

}  // namespace safety
}  // namespace deepway