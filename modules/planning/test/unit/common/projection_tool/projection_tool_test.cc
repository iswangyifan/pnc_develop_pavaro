#include "common/projection_tool/projection_tool.h"

#include <cmath>

#include "gtest/gtest.h"

namespace deepway {
namespace planning {
namespace test {

class ProjectionToolTest : public ::testing::Test {};

// Reference values from an independent Kruger-series UTM (WGS84, zone 50N).
TEST_F(ProjectionToolTest, LonLatToUtm_KnownPointInZone50) {
  double e = 0.0, n = 0.0;
  ProjectionTool::convert_lonlat2utm(116.391, 39.907, e, n);
  EXPECT_NEAR(e, 447945.3, 1.0);
  EXPECT_NEAR(n, 4417612.7, 1.0);
}

TEST_F(ProjectionToolTest, CentralMeridian_MapsToFalseEasting) {
  double e = 0.0, n = 0.0;
  ProjectionTool::convert_lonlat2utm(117.0, 30.0, e, n);  // zone 50 central meridian
  EXPECT_NEAR(e, 500000.0, 1e-3);
  EXPECT_NEAR(n, 3318785.4, 1.0);
}

TEST_F(ProjectionToolTest, RoundTrip_UtmBackToLonLat) {
  const double lon = 116.391, lat = 39.907;
  double e = 0.0, n = 0.0;
  ProjectionTool::convert_lonlat2utm(lon, lat, e, n);
  double lon2 = 0.0, lat2 = 0.0;
  ProjectionTool::convert_utm2lonlat(e, n, lon2, lat2, 50, false);
  EXPECT_NEAR(lon2, lon, 1e-5);
  EXPECT_NEAR(lat2, lat, 1e-5);
}

TEST_F(ProjectionToolTest, SouthernHemisphere_AppliesFalseNorthing) {
  double lon_n = 0.0, lat_n = 0.0, lon_s = 0.0, lat_s = 0.0;
  ProjectionTool::convert_utm2lonlat(450000.0, 4400000.0, lon_n, lat_n, 50, false);
  ProjectionTool::convert_utm2lonlat(450000.0, 4400000.0 + 10000000.0, lon_s, lat_s, 50, true);
  EXPECT_NEAR(lon_s, lon_n, 1e-9);
  EXPECT_NEAR(lat_s, lat_n, 1e-9);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
