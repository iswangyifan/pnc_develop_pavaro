/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// Tools.h
#ifndef SAFETY_EAES_TOOLS_H
#define SAFETY_EAES_TOOLS_H

#include <cstdint>

namespace deepway {
namespace safety {

#ifndef M_PI_F
#define M_PI_F 3.14159265358979323846f  // float
#endif

struct Vec2 {
  float x, y;
  Vec2(float _x = 0, float _y = 0) : x(_x), y(_y) {}
  Vec2 operator-(const Vec2& other) const {
    return Vec2(x - other.x, y - other.y);
  }
  float dot(const Vec2& other) const { return x * other.x + y * other.y; }
  void normalize();
};

class MathUtils {
 public:
  MathUtils() = default;
  ~MathUtils() = default;

  static float SafeDivision(float numerator, float denominator, float default_value);

  static void LowPassFilter(float input, float& output, float tau, float task_period_s);

  static float LinearInterpolation(float x, const float* x_table, const float* y_table, int table_size);

  static float NormalizeAngle(float angle);
};

class Kalman1D {
 public:
  Kalman1D() = default;
  ~Kalman1D() = default;

  void Init(float init_x, float init_P, float Q, float R);

  float Update(float z);

  void Reset();

  float GetState() const { return x_; }

  bool IsInitialized() const { return initialized_; }

 private:
  float x_ = 0.0f;
  float P_ = 1.0f;
  float Q_ = 0.01f;
  float R_ = 0.05f;
  bool initialized_ = false;
};

class RectCollisionDetector {
 public:
  RectCollisionDetector() = default;
  ~RectCollisionDetector() = default;

  static bool IsRectOverlap(const float rect1[8], const float rect2[8]);

  static void GetLinePara(float x1, float y1, float x2, float y2, float line_para[3]);

  static float PointInLine(float x, float y, const float line_para[3]);

  static void GetInterval(const float rect[8], const Vec2& axis, float& minProj, float& maxProj);
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_EAES_TOOLS_H