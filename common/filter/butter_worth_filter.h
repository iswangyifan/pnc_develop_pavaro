/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_FILTER_BUTTER_WORTH_FILTER_H_
#define COMMON_FILTER_BUTTER_WORTH_FILTER_H_

#include <complex>
#include "common/filter/biquad_filter.h"

namespace deepway {
namespace pnc {

typedef std::complex<double> complex_double;

class ButterworthFilter {
 public:
  ButterworthFilter() {}
  ~ButterworthFilter() {}

  static std::vector<complex_double> prototypeAnalogLowPass(int filterOrder);

  bool loPass(double fs, double f1, double f2, int filterOrder,
              std::vector<BiquadFilter>& coeffs, double& overallGain) {
    return coefficients(kLoPass, fs, f1, f2, filterOrder, coeffs, overallGain);
  }

  bool hiPass(double fs, double f1, double f2, int filterOrder,
              std::vector<BiquadFilter>& coeffs, double& overallGain) {
    return coefficients(kHiPass, fs, f1, f2, filterOrder, coeffs, overallGain);
  }

  bool bandPass(double fs, double f1, double f2, int filterOrder,
                std::vector<BiquadFilter>& coeffs, double& overallGain) {
    return coefficients(kBandPass, fs, f1, f2, filterOrder, coeffs,
                        overallGain);
  }

  bool bandStop(double fs, double f1, double f2, int filterOrder,
                std::vector<BiquadFilter>& coeffs, double& overallGain) {
    return coefficients(kBandStop, fs, f1, f2, filterOrder, coeffs,
                        overallGain);
  }

  enum FILTER_TYPE {
    kLoPass = 10000,
    kHiPass = 10001,
    kBandPass = 10002,
    kBandStop = 10003,
    kLoShelf = 10004,
    kHiShelf = 10005,    // high order EQ
    kParametric = 10006  // high order EQ
  };

  //******************************************************************************

  // generic coeffs
  bool coefficients(FILTER_TYPE filter, const double fs,
                    const double freq1_cutoff, const double freq2_cutoff,
                    const int filterOrder, std::vector<BiquadFilter>& coeffs,
                    double& overallGain);

  // high order EQ
  bool coefficientsEQ(FILTER_TYPE filter, const double fs, const double f1,
                      const double f2, const int filterOrder,
                      std::vector<BiquadFilter>& coeffs, double overallGain);

 private:
  double blt(complex_double& sz);
  bool s2Z();
  bool zp2SOS();

  // Private helper methods to convert the lowpass analog prototype to the
  // desired filter type
  void convert2lopass();
  void convert2hipass();
  void convert2bandpass();
  void convert2bandstop();

  // Internal state used during computation of coefficients
  double f1, f2;

  int numPoles, numZeros;
  std::vector<complex_double> zeros;
  std::vector<complex_double> poles;

  double Wc;  // Omega cutoff == passband edge freq
  double bw;  // Bandwidth

  double gain;
  double preBLTgain;

  int nba;
  double* ba;
};

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_FILTER_BUTTER_WORTH_FILTER_H_