/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_FILTER_BIQUAD_FILTER_H_
#define COMMON_FILTER_BIQUAD_FILTER_H_

#include <complex>
#include <vector>

namespace deepway {
namespace pnc {

// A biquad filter expression:
// y[n] = b0 * x[n] + b1 * x[n-1] + b2 * x[n-2] + a1 * y[n-1] + a2 * y[n-2];

class BiquadFilter {
 public:
  BiquadFilter() {};
  ~BiquadFilter() {};

  // Coefficients are public, as client classes and test harnesses need direct
  // access. Special accessors to better encapsulate data, would be less
  // readable, so skipping for pedagogical reasons. Another idea would be to
  // make this a struct.
  //
  double b0, b1, b2, a1, a2;  // second order section variable
  double a3, a4, b3, b4;      // fourth order section variables

  // Coefficients for a DF2T fourth order section (Used for EQ filters)
  void DF2TFourthOrderSection(double B0, double B1, double B2, double B3,
                              double B4, double A0, double A1, double A2,
                              double A3, double A4);

  // Coefficients for a DF2T biquad section.
  void DF2TBiquadFilter(double B0, double B1, double B2, double A0, double A1,
                  double A2);
};

class BiquadFilterChain {
 public:
  BiquadFilterChain(int count);

  BiquadFilterChain();
  ~BiquadFilterChain() {};

  void resize(int count);
  void reset();

  // Process the biquad filter chain on the input buffer, write to output buffer
  // buffers arrays contain count elements with a single stride separating
  // successive elements.
  void processBiquadFilter(const double* input, double* output, const int stride,
                     const int count, const BiquadFilter* coeffs);

  // Extension for fourth order sections
  void processFourthOrderSections(const double* input, double* output, int stride,
                                  int count, const BiquadFilter* coeffs);

 private:
  int numFilters;
  double _xn1, _xn2;
  std::vector<double> _yn, _yn1, _yn2;

  // Fourth order section variables
  double xn3, xn4;
  std::vector<double> _yn3, _yn4;

  void allocate(int count);
};

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_FILTER_BIQUAD_FILTER_H_