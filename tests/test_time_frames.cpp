#include <doctest/doctest.h>

#include <cmath>
#include <stdexcept>
#include <string>

#include "fts/constants.hpp"
#include "fts/ephemeris.hpp"
#include "fts/time_frames.hpp"
#include "fts/vec3.hpp"

using namespace fts;

TEST_CASE("geodetic round trip") {
  Geodetic g{35.0 * c::DEG, 127.0 * c::DEG, 500e3};
  Vec3 r = geodetic_to_ecef(g);
  Geodetic g2 = ecef_to_geodetic(r);
  Vec3 r2 = geodetic_to_ecef(g2);
  CHECK(norm(r2 - r) < 1e-6);
  CHECK(std::abs(g2.lat - g.lat) < 1e-12);
  CHECK(std::abs(g2.lon - g.lon) < 1e-12);
  CHECK(std::abs(g2.h - g.h) < 1e-6);
}

TEST_CASE("geodetic special points") {
  Geodetic e = ecef_to_geodetic({c::WGS84_A, 0.0, 0.0});
  CHECK(std::abs(e.lat) < 1e-12);
  CHECK(std::abs(e.h) < 1e-6);
  Geodetic p = ecef_to_geodetic({0.0, 0.0, c::WGS84_A * (1.0 - c::WGS84_F)});
  CHECK(std::abs(p.lat - c::PI / 2) < 1e-12);
  CHECK(std::abs(p.h) < 1e-6);
  CHECK_FALSE(std::isnan(p.lat));
  CHECK_FALSE(std::isnan(p.lon));
  CHECK_FALSE(std::isnan(p.h));
}

TEST_CASE("day of year") {
  CHECK(day_of_year(3, 21) == 80);
  CHECK(day_of_year(1, 1) == 1);
  CHECK(day_of_year(12, 31) == 365);
}

TEST_CASE("invalid dates and hours throw") {
  CHECK_THROWS_AS(day_of_year(2, 29), std::invalid_argument);
  CHECK_THROWS_AS(day_of_year(13, 1), std::invalid_argument);
  CHECK_THROWS_AS(day_of_year(4, 31), std::invalid_argument);
  CHECK_THROWS_WITH_AS(day_of_year(13, 1), doctest::Contains("month"), std::invalid_argument);
  CHECK_THROWS_WITH_AS(day_of_year(4, 31), doctest::Contains("day"), std::invalid_argument);
  CHECK_THROWS_AS(make_world_epoch({3, 21, 24.0, 0.0}), std::invalid_argument);
  CHECK_THROWS_AS(make_world_epoch({3, 21, -0.5, 0.0}), std::invalid_argument);
  CHECK_THROWS_WITH_AS(make_world_epoch({3, 21, 24.0, 0.0}), doctest::Contains("hour"),
                       std::invalid_argument);
}

TEST_CASE("world epoch") {
  WorldEpoch a = make_world_epoch({3, 21, 12.0, 0.0});
  CHECK(std::abs(a.sun_lon0 - c::PI / 365.25) < 1e-15);
  CHECK(a.moon_days0 == doctest::Approx(445.0).epsilon(1e-15));

  double lon = 127.0 * c::DEG;
  WorldEpoch b = make_world_epoch({7, 4, 9.5, lon});
  double alpha = sun_ra_from_ecliptic_lon(b.sun_lon0);
  double t = (b.theta0 + lon - alpha) / (2 * c::PI) * 24.0 + 12.0;
  t = std::fmod(std::fmod(t, 24.0) + 24.0, 24.0);
  CHECK(std::abs(t - 9.5) < 1e-9);
}

TEST_CASE("shift_epoch matches ephemeris at t") {
  const WorldEpoch e = make_world_epoch({3, 21, 12.0, 0.0});
  const double T = 12345.6;
  const Ephemeris a(e), b(shift_epoch(e, T));
  auto rel = [](const Vec3& x, const Vec3& y) {
    return norm(Vec3{x.x - y.x, x.y - y.y, x.z - y.z}) / norm(y);
  };
  CHECK(rel(b.sun_position(0), a.sun_position(T)) < 1e-12);
  CHECK(rel(b.moon_position(0), a.moon_position(T)) < 1e-12);
  CHECK(std::abs(b.earth_rotation_angle(0) - a.earth_rotation_angle(T)) <
        1e-12 * std::abs(a.earth_rotation_angle(T)));
}
