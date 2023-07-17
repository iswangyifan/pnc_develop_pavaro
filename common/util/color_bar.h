/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_UTIL_COLORBAR_H_
#define COMMON_UTIL_COLORBAR_H_

#include <vector>

#include "common/design_pattern/singleton.h"

namespace deepway {
namespace pnc {

class ColorBar {
 public:
  // right: blue
  // left: red
  void GetRGBRate(const float rate, float* r_rate, float* g_rate,
                  float* b_rate) {
    float r, g, b;
    int len = rate * size;
    if (len < 0) {
      len = 0;
    }
    if (len >= size) {
      len = size;
    }
    *r_rate = R[len] / 255.0;
    *g_rate = G[len] / 255.0;
    *b_rate = B[len] / 255.0;
  }

 private:
  ColorBar() {
    Init();
    size = R.size();
  }
  DECLARE_SINGLETON(ColorBar)

  int size;
  std::vector<float> R, G, B;
  void Init() {
    for (int i = 0; i < 255 - 140; i++) {
      R.push_back(140 + i);
      G.push_back(0.0);
      B.push_back(0.0);
    }
    for (int i = 0; i < 255; i++) {
      R.push_back(255);
      G.push_back(i);
      B.push_back(0.0);
    }
    for (int i = 0; i < 255; i++) {
      R.push_back(255 - i);
      G.push_back(255);
      B.push_back(i);
    }
    for (int i = 0; i < 255; i++) {
      R.push_back(0.0);
      G.push_back(255 - i);
      B.push_back(255);
    }
    for (int i = 0; i < 255 - 140; i++) {
      R.push_back(0.0);
      G.push_back(0.0);
      B.push_back(255 - i);
    }
  }
};

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_UTIL_COLORBAR_H_