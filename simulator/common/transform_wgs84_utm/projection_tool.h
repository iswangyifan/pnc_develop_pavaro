#include <iostream>
#include <iomanip>
#include <vector>
#include <math.h>

#define Math_PI 3.14159265358979323846
#define MAJOR_RADIUS 6378137.0
#define MINOR_RADIUS 6356752.314
#define SCALE_FACTOR 0.9996

class ProjectionTool{
public:
    ProjectionTool() {
        //do nothing
    }

    ~ProjectionTool(){
        //do nothing
    }
   

    static void convert_lonlat2utm(const double longitude, const double latitude, double &UTME, double &UTMN);

    static void convert_utm2lonlat(double UTME, double UTMN, double &longitude, double &latitude, int zone = 50, bool southhemi = false);
   
private:
    
    static double getFootpointLatitude(double y){

        /* Precalculate n (Eq. 10.18) */
        double n = (MAJOR_RADIUS - MINOR_RADIUS) / (MAJOR_RADIUS + MINOR_RADIUS);

        /* Precalculate alpha_ (Eq. 10.22) */
        /* (Same as alpha in Eq. 10.17) */
        double alpha_ = ((MAJOR_RADIUS + MINOR_RADIUS) / 2.0)
                * (1 + (std::pow (n, 2.0) / 4) + (std::pow (n, 4.0) / 64));

        /* Precalculate y_ (Eq. 10.23) */
        double y_ = y / alpha_;

        /* Precalculate beta_ (Eq. 10.22) */
        double beta_ = (3.0 * n / 2.0) + (-27.0 * std::pow (n, 3.0) / 32.0)
                + (269.0 * std::pow (n, 5.0) / 512.0);

        /* Precalculate gamma_ (Eq. 10.22) */
        double gamma_ = (21.0 * std::pow (n, 2.0) / 16.0)
                + (-55.0 * std::pow (n, 4.0) / 32.0);

        /* Precalculate delta_ (Eq. 10.22) */
        double delta_ = (151.0 * std::pow (n, 3.0) / 96.0)
                + (-417.0 * std::pow (n, 5.0) / 128.0);

        /* Precalculate epsilon_ (Eq. 10.22) */
        double epsilon_ = (1097.0 * std::pow (n, 4.0) / 512.0);

        /* Now calculate the sum of the series (Eq. 10.21) */
        double result = y_ + (beta_ * std::sin (2.0 * y_))
                + (gamma_ * std::sin (4.0 * y_))
                + (delta_ * std::sin (6.0 * y_))
                + (epsilon_ * std::sin (8.0 * y_));

        return result;
    }

    static std::vector<double> mapPointToLatLng(double x, double y, double lambda0) {

         /* Get the value of phif, the footpoint latitude. */
        double phif = getFootpointLatitude (y);

        /* Precalculate ep2 */
        double ep2 = (std::pow (MAJOR_RADIUS, 2.0) - std::pow (MINOR_RADIUS, 2.0))
                / std::pow (MINOR_RADIUS, 2.0);

        /* Precalculate cos (phif) */
        double cf = std::cos (phif);

        /* Precalculate nuf2 */
        double nuf2 = ep2 * std::pow (cf, 2.0);

        /* Precalculate Nf and initialize Nfpow */
        double Nf = std::pow (MAJOR_RADIUS, 2.0) / (MINOR_RADIUS * std::sqrt (1 + nuf2));
        double Nfpow = Nf;

        /* Precalculate tf */
        double tf = std::tan (phif);
        double tf2 = tf * tf;
        double tf4 = tf2 * tf2;

        /* Precalculate fractional coefficients for x**n in the equations
           below to simplify the expressions for latitude and longitude. */
        double x1frac = 1.0 / (Nfpow * cf);

        Nfpow *= Nf;   /* now equals Nf**2) */
        double x2frac = tf / (2.0 * Nfpow);

        Nfpow *= Nf;   /* now equals Nf**3) */
        double x3frac = 1.0 / (6.0 * Nfpow * cf);

        Nfpow *= Nf;   /* now equals Nf**4) */
        double x4frac = tf / (24.0 * Nfpow);

        Nfpow *= Nf;   /* now equals Nf**5) */
        double x5frac = 1.0 / (120.0 * Nfpow * cf);

        Nfpow *= Nf;   /* now equals Nf**6) */
        double x6frac = tf / (720.0 * Nfpow);

        Nfpow *= Nf;   /* now equals Nf**7) */
        double x7frac = 1.0 / (5040.0 * Nfpow * cf);

        Nfpow *= Nf;   /* now equals Nf**8) */
        double x8frac = tf / (40320.0 * Nfpow);

        /* Precalculate polynomial coefficients for x**n.
           -- x**1 does not have a polynomial coefficient. */
        double x2poly = -1.0 - nuf2;

        double x3poly = -1.0 - 2 * tf2 - nuf2;

        double x4poly = 5.0 + 3.0 * tf2 + 6.0 * nuf2 - 6.0 * tf2 * nuf2
                - 3.0 * (nuf2 *nuf2) - 9.0 * tf2 * (nuf2 * nuf2);

        double x5poly = 5.0 + 28.0 * tf2 + 24.0 * tf4 + 6.0 * nuf2 + 8.0 * tf2 * nuf2;

        double x6poly = -61.0 - 90.0 * tf2 - 45.0 * tf4 - 107.0 * nuf2
                + 162.0 * tf2 * nuf2;

        double x7poly = -61.0 - 662.0 * tf2 - 1320.0 * tf4 - 720.0 * (tf4 * tf2);

        double x8poly = 1385.0 + 3633.0 * tf2 + 4095.0 * tf4 + 1575 * (tf4 * tf2);

        /* Calculate latitude */
        double lat_rad = phif + x2frac * x2poly * (x * x)
                + x4frac * x4poly * std::pow (x, 4.0)
                + x6frac * x6poly * std::pow (x, 6.0)
                + x8frac * x8poly * std::pow (x, 8.0);

        /* Calculate longitude */
        double lng_rad = lambda0 + x1frac * x
                + x3frac * x3poly * std::pow (x, 3.0)
                + x5frac * x5poly * std::pow (x, 5.0)
                + x7frac * x7poly * std::pow (x, 7.0);

        lng_rad = lng_rad * 180 / Math_PI;
        lat_rad = lat_rad * 180 / Math_PI;

        std::vector<double> result;
        result.push_back(lng_rad);
        result.push_back(lat_rad);
        return result;
    }

};