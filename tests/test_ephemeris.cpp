#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>

#include "fts/constants.hpp"
#include "fts/ephemeris.hpp"
#include "fts/time_frames.hpp"
#include "fts/vec3.hpp"

using namespace fts;

namespace {
// Ecliptic latitude/longitude of an equatorial vector.
void to_ecliptic(const Vec3& v, double& lon, double& lat) {
  double ce = std::cos(c::OBLIQUITY_RAD), se = std::sin(c::OBLIQUITY_RAD);
  double x = v.x, y = v.y * ce + v.z * se, z = -v.y * se + v.z * ce;
  lon = std::atan2(y, x);
  lat = std::atan2(z, std::hypot(x, y));
}
}  // namespace

TEST_CASE("sun position") {
  Ephemeris e(WorldEpoch{0.7, 0.0, 0.0});
  for (double t = 0; t < 4e7; t += 1.234e6)
    CHECK(std::abs(norm(e.sun_position(t)) - c::AU) < 1e-12 * c::AU);
  Ephemeris e0(WorldEpoch{0.0, 0.0, 0.0});
  Vec3 p = e0.sun_position(0.0);
  CHECK(std::abs(p.x / c::AU - 1.0) < 1e-12);
  CHECK(std::abs(p.y) < 1e-3);
  CHECK(std::abs(p.z) < 1e-3);
}

TEST_CASE("epoch consistency") {
  Ephemeris e(make_world_epoch({3, 21, 12.0, 0.0}));
  CHECK(std::abs(e.day_of_year(0.0) - 80.5) < 1e-9);
  CHECK(std::abs(e.greenwich_solar_seconds(0.0) - 43200.0) < 1e-6);
}

TEST_CASE("moon orbit shape") {
  Ephemeris e(make_world_epoch({3, 21, 12.0, 0.0}));
  double rmin = 1e30, rmax = 0, latmax = 0;
  for (int h = 0; h <= 365 * 24; ++h) {
    Vec3 m = e.moon_position(h * 3600.0);
    double r = norm(m), lon, lat;
    to_ecliptic(m, lon, lat);
    rmin = std::min(rmin, r);
    rmax = std::max(rmax, r);
    latmax = std::max(latmax, std::abs(lat));
  }
  CHECK(rmin > 363500e3);
  CHECK(rmax < 406000e3);
  CHECK(latmax > 5.10 * c::DEG);
  CHECK(latmax < 5.15 * c::DEG);
}

TEST_CASE("moon sidereal period") {
  Ephemeris e(make_world_epoch({6, 1, 0.0, 0.0}));
  for (double d : {0.0, 100.0, 250.0}) {
    double l1, l2, b;
    to_ecliptic(e.moon_position(d * c::DAY), l1, b);
    to_ecliptic(e.moon_position((d + 27.321661) * c::DAY), l2, b);
    double diff = std::remainder(l2 - l1, 2.0 * c::PI);
    CHECK(std::abs(diff) < 1.5 * c::DEG);
  }
}
