/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/filter/biquad_filter.h"

#include <math.h>


namespace deepway {
namespace pnc {

void BiquadFilter::DF2TFourthOrderSection(double B0, double B1, double B2,
                                          double B3, double B4, double A0,
                                          double A1, double A2, double A3,
                                          double A4) {
  b0 = B0 / A0;
  b1 = B1 / A0;
  b2 = B2 / A0;
  b3 = B3 / A0;
  b4 = B4 / A0;

  a1 = (-A1) /
       A0;  // The negation conforms the Direct-Form II Transposed discrete-time
  a2 = (-A2) / A0;  // filter (DF2T) coefficients to the expectations of the
                    // process function.
  a3 = (-A3) / A0;
  a4 = (-A4) / A0;
}

void BiquadFilter::DF2TBiquadFilter(double B0, double B1, double B2, double A0,
                                    double A1, double A2) {
  b0 = B0 / A0;
  b1 = B1 / A0;
  b2 = B2 / A0;
  a1 = (-A1) /
       A0;  // The negation conforms the Direct-Form II Transposed discrete-time
  a2 = (-A2) / A0;  // filter (DF2T) coefficients to the expectations of the
                    // process function.
}

void BiquadFilterChain::allocate(int count) {
  numFilters = count;
  _yn.resize(numFilters);
  _yn1.resize(numFilters);
  _yn2.resize(numFilters);

  // Fourth order sections
  _yn3.resize(numFilters);
  _yn4.resize(numFilters);
}

BiquadFilterChain::BiquadFilterChain() : numFilters(0) {}

BiquadFilterChain::BiquadFilterChain(int count) {
  allocate(count);
  reset();
}

void BiquadFilterChain::resize(int count) { allocate(count); }

void BiquadFilterChain::reset() {
  _xn1 = 0;
  _xn2 = 0;

  for (int i = 0; i < numFilters; i++) {
    _yn[i] = 0;
    _yn1[i] = 0;
    _yn2[i] = 0;

    // Fourth order sections
    _yn3[i] = 0;
    _yn4[i] = 0;
  }
}

void BiquadFilterChain::processBiquadFilter(const double* input, double* output,
                                            const int stride, const int count,
                                            const BiquadFilter* coeffs) {
  double* yn = &_yn[0];
  double* yn1 = &_yn1[0];
  double* yn2 = &_yn2[0];

  for (int n = 0; n < count; n++) {
    double xn = *input;

    yn[0] = coeffs[0].b0 * xn + coeffs[0].b1 * _xn1 + coeffs[0].b2 * _xn2 +
            coeffs[0].a1 * yn1[0] + coeffs[0].a2 * yn2[0];

    for (int i = 1; i < numFilters; i++) {
      yn[i] = coeffs[i].b0 * yn[i - 1] + coeffs[i].b1 * yn1[i - 1] +
              coeffs[i].b2 * yn2[i - 1] + coeffs[i].a1 * yn1[i] +
              coeffs[i].a2 * yn2[i];
    }

    // Shift delay line elements.
    for (int i = 0; i < numFilters; i++) {
      yn2[i] = yn1[i];
      yn1[i] = yn[i];
    }
    _xn2 = _xn1;
    _xn1 = xn;

    // Store result and stride
    *output = yn[numFilters - 1];

    input += stride;
    output += stride;
  }
}

void BiquadFilterChain::processFourthOrderSections(const double* input,
                                                   double* output,
                                                   const int stride,
                                                   const int count,
                                                   const BiquadFilter* coeffs) {
  double* yn = &_yn[0];
  double* yn1 = &_yn1[0];
  double* yn2 = &_yn2[0];
  double* yn3 = &_yn3[0];
  double* yn4 = &_yn4[0];

  for (int n = 0; n < count; n++) {
    double xn = *input;

    yn[0] = coeffs[0].b0 * xn + coeffs[0].b1 * _xn1 + coeffs[0].b2 * _xn2 +
            coeffs[0].b3 * xn3 + coeffs[0].b4 * xn4 +

            coeffs[0].a1 * yn1[0] + coeffs[0].a2 * yn2[0] +
            coeffs[0].a3 * yn3[0] + coeffs[0].a4 * yn4[0];

    for (int i = 1; i < numFilters; i++) {
      yn[i] = coeffs[i].b0 * yn[i - 1] + coeffs[i].b1 * yn1[i - 1] +
              coeffs[i].b2 * yn2[i - 1] + coeffs[i].b3 * yn3[i - 1] +
              coeffs[i].b4 * yn4[i - 1] +

              coeffs[i].a1 * yn1[i] + coeffs[i].a2 * yn2[i] +
              coeffs[i].a3 * yn3[i] + coeffs[i].a4 * yn4[i];
    }

    // Shift delay line elements.
    for (int i = 0; i < numFilters; i++) {
      yn4[i] = yn3[i];
      yn3[i] = yn2[i];
      yn2[i] = yn1[i];
      yn1[i] = yn[i];
    }

    xn4 = xn3;
    xn3 = _xn2;
    _xn2 = _xn1;
    _xn1 = xn;

    // Store result and stride
    *output = yn[numFilters - 1];

    input += stride;
    output += stride;
  }
}

}  // namespace pnc
}  // namespace deepway